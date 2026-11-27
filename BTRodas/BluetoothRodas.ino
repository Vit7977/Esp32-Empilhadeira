/*
 * TESTE: RODAS + GARFO por Bluetooth (BLE) – ESP32-C3 Super Mini + 2x L298N
 * (sem sensores e sem Wi-Fi — só para testar os 3 motores)
 *
 * ===================== LIGAÇÕES =====================
 * L298N #1 (rodas):  ENA->5  IN1->6  IN2->7  IN3->8  IN4->9  ENB->10 (sem jumpers ENA/ENB)
 *                    OUT1/OUT2 = roda esquerda | OUT3/OUT4 = roda direita
 *                    5V -> 5V do ESP32 | jumper 5V EN colocado
 * L298N #2 (garfo):  IN1->3  IN2->4  | jumper no ENA | OUT1/OUT2 = motor do garfo
 *                    5V NÃO ligado | jumper 5V EN colocado
 * Bateria (2x 18650 em série, ~7,4 V): + -> 12V das duas L298N | - -> GND das duas
 * GND COMUM: bateria, L298N #1, L298N #2 e ESP32 todos ligados juntos
 *
 * O ESP32-C3 só tem Bluetooth Low Energy (BLE). Não existe Bluetooth "clássico"
 * nele, por isso a biblioteca BluetoothSerial NÃO funciona neste chip.
 *
 * ===================== APP DA EMPILHADEIRA (joystick analógico) =====================
 * O app (tela "Joystick") conecta sozinho em "EMPILHADEIRA-BLE" e envia, a cada 100 ms:
 *     "x,y,garfo"     ex.: "35,-80,0"
 *   x     = -100 (esquerda) .. 100 (direita)
 *   y     = -100 (trás)     .. 100 (frente)
 *   garfo = -100 (desce)    .. 100 (sobe), perto de 0 = garfo parado
 * Botões do app: "PARAR" (para tudo) e "BASE" (GARFO 0%: desce até a base).
 * Se ficar FAILSAFE_JOYSTICK_MS sem receber pacote do joystick, rodas e garfo param.
 *
 * ===================== GARFO =====================
 * 1 motor DC numa 2ª L298N, SEM controle de velocidade:
 *   canal A: jumper no ENA (sempre habilitado), IN1 -> GPIO 3, IN2 -> GPIO 4,
 *   motor em OUT1/OUT2
 * Fins de curso: desligados (FIM_TOPO/FIM_BASE = -1)
 * Parado = motor freado (IN1 e IN2 em HIGH), para o garfo não cair sozinho.
 * Slider do app: o garfo sobe/desce ENQUANTO você segura, até o limite; soltou = para.
 * Comandos de um toque (C/X do Bluefruit, GARFO 0%): param sozinhos em TEMPO_MAX_GARFO_MS.
 *
 * ===================== BLUEFRUIT CONNECT (teste) =====================
 * Continua funcionando com o app "Bluefruit Connect" (Adafruit):
 *   Controller -> Control Pad
 *   Setas = anda enquanto segura | 1 = teste automático | 2/3 = vel +/- | 4 = parar
 * Comandos de texto (aba "UART"):
 *   F = frente, T = trás, E = esquerda, D = direita, S = parar tudo
 *   C = garfo sobe, X = garfo desce, G = para o garfo
 *   A = teste automático, 0..9 = velocidade (0 = 0%, 9 = 100%)
 *
 * Placa na IDE Arduino: "ESP32C3 Dev Module" (ou "Nologo ESP32C3 Super Mini")
 * Ative: Tools -> USB CDC On Boot -> Enabled  (para ver o Serial Monitor)
 * Funciona com o core ESP32 2.x e 3.x.
 */

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ===================== PINOS =====================
// Motor esquerdo
#define ENA 5
#define IN1 6
#define IN2 7

// Motor direito
#define ENB 10
#define IN3 8
#define IN4 9

// Se uma roda girar ao contrário, troque para true (ou inverta os fios do motor)
const bool INVERTE_ESQ = true;
const bool INVERTE_DIR = true;

// Motor do garfo (canal A da L298N #2, com o JUMPER no ENA -> sem controle de velocidade)
#define GARFO_IN1 3
#define GARFO_IN2 4

// ENA do garfo: -1 = usando o jumper na L298N (padrão).
// Ou tire o jumper e ligue o ENA num GPIO livre; o ESP32 deixa em HIGH (motor habilitado).
#define GARFO_ENA -1

// Chaves de fim de curso do garfo (contato NA entre o pino e o GND).
// -1 = sem chave: o garfo para só pelo tempo máximo (TEMPO_MAX_GARFO_MS).
#define FIM_TOPO -1
#define FIM_BASE -1

const bool INVERTE_GARFO = true;               // se "sobe" estiver descendo, troque para true
// Tempo máximo do garfo ligado com comandos de UM toque (Bluefruit "C"/"X" e botão GARFO 0%).
// Pelo slider do app NÃO há esse limite: o garfo anda enquanto você segura o slider
// e para quando solta (ou se o app parar de enviar por 500 ms).
const unsigned long TEMPO_MAX_GARFO_MS = 0;
// Limite de segurança mesmo segurando o slider (0 = sem limite).
// Ex.: 8000 para cortar o motor depois de 8 s seguidos, caso alguém esqueça o dedo.
const unsigned long TEMPO_MAX_GARFO_APP_MS = 0;
const int ZONA_MORTA_GARFO = 15;                // % do slider ignorado perto do centro

// ===================== PWM =====================
const int PWM_FREQ = 1000;   // Hz
const int PWM_RES  = 8;      // 0..255
#if ESP_ARDUINO_VERSION_MAJOR < 3
const int CANAL_A = 0;
const int CANAL_B = 1;
#endif

int velocidade = 255;          // 0..255 (velocidade máxima / inicial)
const int VEL_CURVA = 255;      // % da velocidade usada nas curvas

// ===================== JOYSTICK ANALÓGICO =====================
const int ZONA_MORTA   = 8;    // % do joystick ignorado perto do centro
const int PWM_MINIMO   = 255;   // PWM mínimo para o motor vencer o atrito (0 = desliga)
const unsigned long FAILSAFE_JOYSTICK_MS = 500; // para se o app parar de mandar pacotes

bool          modoJoystick   = false;  // true enquanto o app estiver mandando "x,y,e"
unsigned long ultimoJoystickMs = 0;

// ===================== BLE (Nordic UART Service) =====================
#define NOME_BLE      "EMPILHADEIRA-BLE"
#define SERVICE_UUID  "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define RX_UUID       "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // celular -> ESP
#define TX_UUID       "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  // ESP -> celular

BLEServer*         servidor = nullptr;
BLECharacteristic* txChar   = nullptr;
volatile bool conectado      = false;
bool          estavaConectado = false;

// Comando recebido (o callback do BLE roda em outra tarefa; o loop processa)
portMUX_TYPE  travaComando = portMUX_INITIALIZER_UNLOCKED;
volatile bool temComando   = false;
char          comandoBuf[64];
volatile bool pedirBase    = false;   // botão "GARFO 0%" do app
volatile bool pedirParar   = false;   // botão "PARAR" do app

volatile bool pedirTeste = false;
unsigned long ultimoComandoMs = 0;
const unsigned long FAILSAFE_MS = 0; // 0 = desligado (vale para os comandos do Bluefruit)

// ===================== MOTORES =====================
void escreverPWM(int pino, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pino, duty);
#else
  ledcWrite(pino == ENA ? CANAL_A : CANAL_B, duty);
#endif
}

// vel: -255 (trás) .. 0 (parado) .. 255 (frente)
void motorEsquerdo(int vel) {
  if (INVERTE_ESQ) vel = -vel;
  vel = constrain(vel, -255, 255);
  if (vel > 0)      { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);  }
  else if (vel < 0) { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
  else              { digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW);  }
  escreverPWM(ENA, abs(vel));
}

void motorDireito(int vel) {
  if (INVERTE_DIR) vel = -vel;
  vel = constrain(vel, -255, 255);
  if (vel > 0)      { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);  }
  else if (vel < 0) { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); }
  else              { digitalWrite(IN3, LOW);  digitalWrite(IN4, LOW);  }
  escreverPWM(ENB, abs(vel));
}

void mover(int esq, int dir) { motorEsquerdo(esq); motorDireito(dir); }
void parar()       { mover(0, 0); }
void frente()      { mover( velocidade,  velocidade); }
void tras()        { mover(-velocidade, -velocidade); }
void esquerda()    { int v = velocidade * VEL_CURVA / 100; mover(-v,  v); } // gira no próprio eixo
void direita()     { int v = velocidade * VEL_CURVA / 100; mover( v, -v); }

// ===================== ENVIO PARA O CELULAR =====================
void enviar(const String& msg) {
  Serial.println(msg);
  if (conectado && txChar) {
    txChar->setValue((uint8_t*)msg.c_str(), msg.length());
    txChar->notify();
  }
}

// ===================== GARFO =====================
int  estadoGarfo  = 0;        // 1 = subindo, -1 = descendo, 0 = parado (freado)
bool garfoAuto    = false;    // true enquanto desce sozinho até a base (botão GARFO 0%)
bool garfoTravado = false;    // true depois de estourar o tempo; libera com o slider no centro
bool garfoPeloApp = false;    // true quando o movimento vem do slider (comando contínuo)
unsigned long inicioGarfoMs = 0;

// Chave fechada = LOW. Sem chave configurada (-1), nunca indica fim de curso.
bool noTopo() { return FIM_TOPO >= 0 && digitalRead(FIM_TOPO) == LOW; }
bool naBase() { return FIM_BASE >= 0 && digitalRead(FIM_BASE) == LOW; }

// dir: 1 sobe, -1 desce, 0 freia
void acionarGarfo(int dir) {
  int d = INVERTE_GARFO ? -dir : dir;
  if (d > 0)      { digitalWrite(GARFO_IN1, HIGH); digitalWrite(GARFO_IN2, LOW);  }
  else if (d < 0) { digitalWrite(GARFO_IN1, LOW);  digitalWrite(GARFO_IN2, HIGH); }
  else            { digitalWrite(GARFO_IN1, HIGH); digitalWrite(GARFO_IN2, HIGH); } // freio
}

void moverGarfo(int dir) {
  if (estadoGarfo == dir) return;          // já está indo nessa direção
  estadoGarfo = dir;
  inicioGarfoMs = millis();
  acionarGarfo(dir);
  // Diagnóstico: aparece no Serial Monitor sempre que o garfo recebe ordem de mover
  Serial.printf("GARFO: %s (IN1=GPIO%d:%d  IN2=GPIO%d:%d)\n",
                dir > 0 ? "SUBINDO" : "DESCENDO",
                GARFO_IN1, digitalRead(GARFO_IN1), GARFO_IN2, digitalRead(GARFO_IN2));
}

void pararGarfo() {
  garfoAuto = false;
  if (estadoGarfo != 0) {
    estadoGarfo = 0;
    acionarGarfo(0);
    Serial.println("GARFO: parado (freio)");
  }
}

void pararTudo() { parar(); pararGarfo(); }

// Comandos de texto (Bluefruit / Serial)
void subirGarfo() {
  garfoAuto = false;
  garfoPeloApp = false;
  if (noTopo()) { enviar("Garfo ja esta no TOPO"); return; }
  moverGarfo(1);
  enviar("Garfo subindo");
}

void descerGarfo() {
  garfoAuto = false;
  garfoPeloApp = false;
  if (naBase()) { enviar("Garfo ja esta na BASE"); return; }
  moverGarfo(-1);
  enviar("Garfo descendo");
}

// Botão "GARFO 0%" do app: desce sozinho até a chave da base
void garfoParaBase() {
  if (naBase()) { pararGarfo(); enviar("Garfo ja esta na BASE"); return; }
  garfoTravado = false;
  garfoPeloApp = false;
  moverGarfo(-1);
  garfoAuto = true;
  enviar("Garfo voltando para a BASE");
}

// Slider do app: g = -100 (desce) .. 100 (sobe)
void garfoApp(int g) {
  if (garfoAuto) {
    if (abs(g) < ZONA_MORTA_GARFO) return;   // slider no centro: deixa a descida automática seguir
    garfoAuto = false;                       // mexeu no slider: volta ao controle manual
  }
  if (abs(g) < ZONA_MORTA_GARFO) { garfoTravado = false; pararGarfo(); return; }
  if (garfoTravado) return;

  // Enquanto o slider estiver fora do centro, o garfo continua indo até o limite
  garfoPeloApp = true;
  if (g > 0) {
    if (noTopo()) { pararGarfo(); return; }
    moverGarfo(1);
  } else {
    if (naBase()) { pararGarfo(); return; }
    moverGarfo(-1);
  }
}

// Chamado no loop: para nos fins de curso ou por tempo
void vigiarGarfo() {
  if (estadoGarfo == 1 && noTopo())  { pararGarfo(); enviar("Garfo no TOPO"); }
  if (estadoGarfo == -1 && naBase()) { pararGarfo(); enviar("Garfo na BASE"); }

  // Pelo slider: sem limite de tempo (ou TEMPO_MAX_GARFO_APP_MS, se configurado).
  // Comandos de um toque (C/X, GARFO 0%): para sozinho depois do tempo máximo.
  unsigned long limite;
  if (garfoPeloApp)   limite = TEMPO_MAX_GARFO_APP_MS;   // 0 = sem limite
  else if (garfoAuto) limite = TEMPO_MAX_GARFO_MS * 2;
  else                limite = TEMPO_MAX_GARFO_MS;

  if (estadoGarfo != 0 && limite > 0 && millis() - inicioGarfoMs > limite) {
    pararGarfo();
    garfoTravado = true;
    enviar("Garfo parado por tempo (verifique o fim de curso)");
  }
}

// ===================== JOYSTICK -> RODAS (tração diferencial) =====================
// Converte -100..100 em PWM, respeitando o PWM mínimo e a velocidade máxima
int paraPWM(int pct) {
  if (pct == 0) return 0;
  int pwm = map(abs(pct), 1, 100, min(PWM_MINIMO, velocidade), velocidade);
  return pct > 0 ? pwm : -pwm;
}

// x: -100..100 (direita +), y: -100..100 (frente +)
void moverJoystick(int x, int y) {
  x = constrain(x, -100, 100);
  y = constrain(y, -100, 100);

  if (abs(x) < ZONA_MORTA) x = 0;
  if (abs(y) < ZONA_MORTA) y = 0;

  // Curva mais suave (mesma ideia do VEL_CURVA das setas)
  x = x * VEL_CURVA / 100;

  // Mistura: frente/trás somado ao giro
  int esq = y + x;
  int dir = y - x;

  // Mantém a proporção entre as rodas se passar de 100%
  int maior = max(abs(esq), abs(dir));
  if (maior > 100) {
    esq = esq * 100 / maior;
    dir = dir * 100 / maior;
  }

  mover(paraPWM(esq), paraPWM(dir));
}

// Pacote "x,y,garfo". Retorna false se o texto não estiver nesse formato.
bool tratarJoystick(const String& cmd) {
  int x, y, e = 0;
  int lidos = sscanf(cmd.c_str(), " %d , %d , %d", &x, &y, &e);
  if (lidos < 2) return false;

  pedirTeste = false;
  modoJoystick = true;
  ultimoJoystickMs = millis();
  moverJoystick(x, y);
  garfoApp(lidos >= 3 ? constrain(e, -100, 100) : 0);
  return true;
}

// ===================== TESTE AUTOMÁTICO =====================
// Espera "ms" milissegundos, mas aborta se chegar comando de parar/desconectar
bool esperar(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (!conectado || !pedirTeste) { parar(); return false; }
    delay(10);
  }
  return true;
}

void testeRodas() {
  pararGarfo();
  enviar("TESTE: inicio");
  struct Passo { const char* nome; int esq; int dir; };
  int v = velocidade;
  Passo passos[] = {
    {"Esquerda FRENTE", v, 0}, {"Esquerda TRAS", -v, 0},
    {"Direita FRENTE",  0, v}, {"Direita TRAS",  0, -v},
    {"Ambas FRENTE",    v, v}, {"Ambas TRAS",   -v, -v},
    {"Gira ESQUERDA",  -v, v}, {"Gira DIREITA",  v, -v},
  };
  for (auto& p : passos) {
    enviar(String("TESTE: ") + p.nome);
    mover(p.esq, p.dir);
    if (!esperar(1500)) { enviar("TESTE: interrompido"); return; }
    parar();
    if (!esperar(500))  { enviar("TESTE: interrompido"); return; }
  }
  // Rampa de velocidade nas duas rodas
  enviar("TESTE: rampa de velocidade");
  for (int d = 0; d <= 255; d += 5) {
    mover(d, d);
    if (!esperar(40)) { enviar("TESTE: interrompido"); return; }
  }
  parar();
  pedirTeste = false;
  enviar("TESTE: fim");
}

// ===================== INTERPRETAÇÃO DE COMANDOS =====================
void ajustarVelocidade(int delta) {
  velocidade = constrain(velocidade + delta, 60, 255);
  enviar("Velocidade: " + String(velocidade * 100 / 255) + "%");
}

// Pacote do Control Pad do Bluefruit Connect: "!B" + botão('1'..'8') + estado('1'/'0') + checksum
void tratarBotao(char botao, bool pressionado) {
  modoJoystick = false;
  if (!pressionado) {                 // soltou seta -> para
    if (botao >= '5' && botao <= '8') parar();
    return;
  }
  switch (botao) {
    case '5': pedirTeste = false; frente();   break; // seta cima
    case '6': pedirTeste = false; tras();     break; // seta baixo
    case '7': pedirTeste = false; esquerda(); break; // seta esquerda
    case '8': pedirTeste = false; direita();  break; // seta direita
    case '1': pedirTeste = true;              break; // teste automático
    case '2': ajustarVelocidade(+25);         break;
    case '3': ajustarVelocidade(-25);         break;
    case '4': pedirTeste = false; pararTudo(); enviar("PARADO"); break;
  }
}

void tratarTexto(String cmd) {
  modoJoystick = false;
  cmd.trim();
  cmd.toUpperCase();
  for (unsigned int i = 0; i < cmd.length(); i++) {
    char c = cmd[i];
    switch (c) {
      case 'F': pedirTeste = false; frente();   enviar("Frente");   break;
      case 'T':
      case 'B': pedirTeste = false; tras();     enviar("Tras");     break;
      case 'E':
      case 'L': pedirTeste = false; esquerda(); enviar("Esquerda"); break;
      case 'D':
      case 'R': pedirTeste = false; direita();  enviar("Direita");  break;
      case 'S': pedirTeste = false; pararTudo(); enviar("Parado");  break;
      case 'C': subirGarfo();  break;
      case 'X': descerGarfo(); break;
      case 'G': pararGarfo(); enviar("Garfo parado"); break;
      case 'A': pedirTeste = true; break;
      default:
        if (c >= '0' && c <= '9') {
          velocidade = map(c - '0', 0, 9, 0, 255);
          enviar("Velocidade: " + String((c - '0') * 100 / 9) + "%");
        }
    }
  }
}

void processarComando(const String& cmd) {
  ultimoComandoMs = millis();
  int pos = cmd.indexOf("!B");
  if (pos >= 0 && cmd.length() >= (unsigned)pos + 4) {
    tratarBotao(cmd[pos + 2], cmd[pos + 3] == '1');
  } else if (cmd.indexOf(',') >= 0 && tratarJoystick(cmd)) {
    // pacote do joystick do app já tratado
  } else {
    tratarTexto(cmd);
  }
}

// ===================== CALLBACKS BLE =====================
class ServidorCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override    { conectado = true; }
  void onDisconnect(BLEServer*) override { conectado = false; pedirTeste = false; }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    String v = String(c->getValue().c_str());   // compatível com core 2.x e 3.x
    v.trim();
    if (v.length() == 0) return;

    // Botões do app: tratados à parte. Assim não são sobrescritos pelo
    // pacote do joystick e não viram letras soltas ("BASE" = B, A, S, E!)
    if (v == "BASE")  { pedirBase = true;  return; }
    if (v == "PARAR") { pedirParar = true; return; }

    portENTER_CRITICAL(&travaComando);
    strlcpy(comandoBuf, v.c_str(), sizeof(comandoBuf));
    temComando = true;
    portEXIT_CRITICAL(&travaComando);
  }
};

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  pinMode(GARFO_IN1, OUTPUT); pinMode(GARFO_IN2, OUTPUT);
  if (GARFO_ENA >= 0) {
    pinMode(GARFO_ENA, OUTPUT);
    digitalWrite(GARFO_ENA, HIGH);   // canal sempre habilitado (velocidade máxima + freio)
  }
  if (FIM_TOPO >= 0) pinMode(FIM_TOPO, INPUT_PULLUP);
  if (FIM_BASE >= 0) pinMode(FIM_BASE, INPUT_PULLUP);
  acionarGarfo(0);   // começa com o garfo freado

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(ENA, PWM_FREQ, PWM_RES);
  ledcAttach(ENB, PWM_FREQ, PWM_RES);
#else
  ledcSetup(CANAL_A, PWM_FREQ, PWM_RES); ledcAttachPin(ENA, CANAL_A);
  ledcSetup(CANAL_B, PWM_FREQ, PWM_RES); ledcAttachPin(ENB, CANAL_B);
#endif
  parar();

  BLEDevice::init(NOME_BLE);
  servidor = BLEDevice::createServer();
  servidor->setCallbacks(new ServidorCallbacks());

  BLEService* servico = servidor->createService(SERVICE_UUID);

  txChar = servico->createCharacteristic(TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());

  BLECharacteristic* rxChar = servico->createCharacteristic(
      RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rxChar->setCallbacks(new RxCallbacks());

  servico->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("Pronto! Abra o Joystick no app (ou procure \"" NOME_BLE "\" no Bluefruit Connect).");
}

void loop() {
  // Conectou
  if (conectado && !estavaConectado) {
    estavaConectado = true;
    delay(300);
    enviar("Conectado! Joystick do app ou Bluefruit: setas | 1 = teste | 2/3 = vel | 4 = parar");
  }

  // Desconectou: para tudo e volta a anunciar
  if (!conectado && estavaConectado) {
    estavaConectado = false;
    modoJoystick = false;
    pedirBase = false;
    pararTudo();
    Serial.println("Desconectado - motores parados");
    delay(300);
    BLEDevice::startAdvertising();
  }

  // Botões do app
  if (pedirParar) {
    pedirParar = false;
    pedirBase = false;
    pedirTeste = false;
    pararTudo();
    enviar("PARADO");
  }
  if (pedirBase) {
    pedirBase = false;
    ultimoJoystickMs = millis();
    garfoParaBase();
  }

  // Comando recebido
  if (temComando) {
    char buf[sizeof(comandoBuf)];
    portENTER_CRITICAL(&travaComando);
    strlcpy(buf, comandoBuf, sizeof(buf));
    temComando = false;
    portEXIT_CRITICAL(&travaComando);
    processarComando(String(buf));
  }

  // Comandos pelo Serial Monitor (teste sem o celular): C = sobe, X = desce, G = para
  if (Serial.available()) {
    String linha = Serial.readStringUntil('\n');
    linha.trim();
    if (linha.length() > 0) processarComando(linha);
  }

  // Teste automático
  if (pedirTeste) testeRodas();

  // Fins de curso / tempo máximo do garfo
  vigiarGarfo();

  // Failsafe do joystick: o app manda pacote a cada 100 ms; se parar de chegar, para
  if (modoJoystick && millis() - ultimoJoystickMs > FAILSAFE_JOYSTICK_MS) {
    modoJoystick = false;
    pararTudo();
    Serial.println("Joystick sem sinal - motores parados");
  }

  // Failsafe opcional (comandos do Bluefruit)
  if (FAILSAFE_MS > 0 && millis() - ultimoComandoMs > FAILSAFE_MS) parar();

  delay(5);
}