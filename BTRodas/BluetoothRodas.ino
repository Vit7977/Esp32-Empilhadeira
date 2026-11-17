/*
 * Controle das rodas por Bluetooth (BLE) – ESP32-C3 Super Mini + ponte H (L298N / similar)
 *
 * O ESP32-C3 só tem Bluetooth Low Energy (BLE). Não existe Bluetooth "clássico"
 * nele, por isso a biblioteca BluetoothSerial NÃO funciona neste chip.
 *
 * ===================== APP DA EMPILHADEIRA (joystick analógico) =====================
 * O app (tela "Joystick") conecta sozinho em "EMPILHADEIRA-BLE" e envia, a cada 100 ms:
 *     "x,y,elevacao"     ex.: "35,-80,0"
 *   x        = -100 (esquerda) .. 100 (direita)
 *   y        = -100 (trás)     .. 100 (frente)
 *   elevacao =    0 (embaixo)  .. 100 (em cima)  -> reservado para o motor do garfo
 * Se ficar FAILSAFE_JOYSTICK_MS sem receber pacote do joystick, os motores param.
 *
 * ===================== BLUEFRUIT CONNECT (teste) =====================
 * Continua funcionando com o app "Bluefruit Connect" (Adafruit):
 *   Controller -> Control Pad
 *   Setas = anda enquanto segura | 1 = teste automático | 2/3 = vel +/- | 4 = parar
 * Comandos de texto (aba "UART"):
 *   F = frente, T = trás, E = esquerda, D = direita, S = parar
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
const bool INVERTE_ESQ = false;
const bool INVERTE_DIR = false;

// ===================== PWM =====================
const int PWM_FREQ = 1000;   // Hz
const int PWM_RES  = 8;      // 0..255
#if ESP_ARDUINO_VERSION_MAJOR < 3
const int CANAL_A = 0;
const int CANAL_B = 1;
#endif

int velocidade = 180;          // 0..255 (velocidade máxima / inicial)
const int VEL_CURVA = 70;      // % da velocidade usada nas curvas

// ===================== JOYSTICK ANALÓGICO =====================
const int ZONA_MORTA   = 8;    // % do joystick ignorado perto do centro
const int PWM_MINIMO   = 70;   // PWM mínimo para o motor vencer o atrito (0 = desliga)
const unsigned long FAILSAFE_JOYSTICK_MS = 500; // para se o app parar de mandar pacotes

bool          modoJoystick   = false;  // true enquanto o app estiver mandando "x,y,e"
unsigned long ultimoJoystickMs = 0;
int           elevacaoAlvo   = 0;      // 0..100 (para o futuro motor do garfo)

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

// Pacote "x,y,elevacao". Retorna false se o texto não estiver nesse formato.
bool tratarJoystick(const String& cmd) {
  int x, y, e = 0;
  int lidos = sscanf(cmd.c_str(), " %d , %d , %d", &x, &y, &e);
  if (lidos < 2) return false;

  pedirTeste = false;
  modoJoystick = true;
  ultimoJoystickMs = millis();
  elevacaoAlvo = constrain(e, 0, 100);

  moverJoystick(x, y);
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
    case '4': pedirTeste = false; parar(); enviar("PARADO"); break;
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
      case 'S': pedirTeste = false; parar();    enviar("Parado");   break;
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
    if (v.length() == 0) return;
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
    parar();
    Serial.println("Desconectado - motores parados");
    delay(300);
    BLEDevice::startAdvertising();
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

  // Teste automático
  if (pedirTeste) testeRodas();

  // Failsafe do joystick: o app manda pacote a cada 100 ms; se parar de chegar, para
  if (modoJoystick && millis() - ultimoJoystickMs > FAILSAFE_JOYSTICK_MS) {
    modoJoystick = false;
    parar();
    Serial.println("Joystick sem sinal - motores parados");
  }

  // Failsafe opcional (comandos do Bluefruit)
  if (FAILSAFE_MS > 0 && millis() - ultimoComandoMs > FAILSAFE_MS) parar();

  delay(5);
}
