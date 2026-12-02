/*
 * EMPILHADEIRA – FIRMWARE COMPLETO
 * ESP32-C3 Super Mini + 2x L298N + HC-SR04 + 2x TCRT5000 + Bluetooth (BLE) + API
 *
 * ===================== LIGAÇÕES =====================
 * L298N #1 (rodas)   ENA->5  IN1->6  IN2->7  IN3->8  IN4->9  ENB->10  (sem jumpers ENA/ENB)
 *                    OUT1/OUT2 = roda esquerda | OUT3/OUT4 = roda direita
 *                    5V -> 5V do ESP32 | jumper 5V EN colocado
 * L298N #2 (garfo)   IN1->3  IN2->4 | jumper no ENA | OUT1/OUT2 = motor do garfo
 *                    5V NÃO ligado | jumper 5V EN colocado
 * TCRT5000 esquerdo  VCC->3V3  GND->GND  D0->GPIO 0
 * TCRT5000 direito   VCC->3V3  GND->GND  D0->GPIO 20
 * HC-SR04            VCC->5V   GND->GND  TRIG->GPIO 1
 *                    ECHO -> [1 kΩ] -> GPIO 21, e GPIO 21 -> [2 kΩ] -> GND (divisor!)
 * Bateria 2x 18650 EM SÉRIE (~7,4 V): + -> 12V das duas L298N | - -> GND das duas
 * Chave de encaixe  (opcional) micro chave NA entre GPIO 2 e GND, no fundo do garfo
 * GND COMUM entre bateria, L298N #1, L298N #2, ESP32 e sensores.
 *
 * ===================== IDE ARDUINO =====================
 * Placa: ESP32C3 Dev Module | Flash Size: 4MB
 * Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)   <- obrigatório se USAR_API = 1
 * USB CDC On Boot: Enabled                              <- obrigatório (GPIO 20/21)
 *
 * ===================== MODOS =====================
 * MANUAL (padrão): controle pelo app (joystick + slider do garfo) ou Bluefruit.
 *
 * AUTÔNOMO: liga com "AUTO" (botão do app, texto, ou botão 2 do Bluefruit).
 *   Ciclo: ORIGEM -> ponto A (pega o palete) -> ponto B (descarrega) -> ORIGEM
 *   0. Descobre o PONTO DE VIAGEM pelo ultrassom: se o garfo está na frente do sensor
 *      SOBE até sair; senão DESCE até aparecer na frente e SOBE até sair.
 *      (Comece com a FRENTE LIVRE: nada a menos de 10 cm do sensor.)
 *   1. Sai da origem seguindo a linha (desacelera a 40 cm, freia a 20 cm).
 *   2. Ponto A: detecta o PALETE (obstáculo parado por TEMPO_CONFIRMA_PALETE_MS)
 *      e para na frente dele. Se o obstáculo se mexer/sair, não é palete.
 *   3. Mede a distância até o palete e CALCULA quanto avançar
 *      (distância + EXTRA_ENCAIXE_CM; ex.: 5 cm -> 5,3 cm). Desce o garfo, avança isso
 *      em PULSOS (bem devagar) e SOBE até o PONTO DE VIAGEM com o palete. Com a chave
 *      de encaixe, só sobe se a chave confirmar.
 *   4. Segue a linha até o ponto B (primeira MARCA depois de pegar o palete).
 *   5. Ponto B: desce o garfo (descarga), dá ré para soltar o palete,
 *      sobe o garfo de volta à altura de viagem e gira 180°.
 *   6. Volta seguindo a linha até a ORIGEM (próxima MARCA), gira 180° (fica virada
 *      para a pista, pronta para o próximo ciclo) e passa para o MANUAL.
 *   Obstáculo no caminho (fora do ponto A) = para e espera liberar.
 *   Sai do autônomo com "MANUAL", PARAR, botão 3/4 do Bluefruit ou mexendo no app.
 *
 * PISTA: faixa preta (fita isolante). MARCA = faixa preta CRUZANDO a linha
 *   (os dois sensores no preto). Coloque uma MARCA na ORIGEM e outra no PONTO B.
 *   O ponto A não precisa de marca: é onde o palete estiver na linha.
 *
 * OBSTÁCULO (HC-SR04): só no modo AUTÔNOMO — abaixo de DIST_OBSTACULO_M bloqueia
 * qualquer movimento PARA A FRENTE (exceto ao encaixar o garfo). No MANUAL não bloqueia.
 *
 * ===================== COMANDOS =====================
 * App: "x,y,garfo" a cada 100 ms (x,y,garfo de -100 a 100) | "PARAR" | "BASE"
 *      "AUTO" / "MANUAL"
 * Bluefruit Control Pad: setas = rodas | 1 = teste das rodas | 2 = modo AUTÔNOMO
 *                        3 = modo MANUAL | 4 = PARAR tudo
 * Texto (Bluefruit UART ou Serial Monitor 115200):
 *   F/T/E/D = frente/trás/esquerda/direita   S = parar tudo   0..9 = velocidade
 *   C/X/G = garfo sobe/desce/para            A = teste das rodas
 *   AUTO / MANUAL = troca o modo (LINHA = AUTO)   PARAR / BASE
 *   P180 / M45 = calibração do RPM estimado   Z = zera a distância percorrida
 *   K20 / J7.5 = calibração dos pulsos de encaixe (cm por pulso)
 *   Q700 = gira 700 ms para a esquerda (para achar o TEMPO_GIRO_90_MS)
 *   GZ / GT = avisa que o garfo está EMBAIXO / EM CIMA   GP = mostra a posição do garfo
 *
 * ===================== TELEMETRIA =====================
 * BLE (a cada 0,5 s): "V:rpmEsq,rpmDir,velocidade_cm_s,distancia_cm"
 * API (a cada 2 s, POST em /api/telemetria): velocidade = RPM estimado,
 *   sensor_linha = "ED" (1 = sensor no preto), obstaculo = 0/1, resto zerado.
 *   Só envia se WIFI_SSID for configurado.
 */

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ===================== ENVIO PARA A API =====================
// 0 = SEM Wi-Fi/API (compila muito mais leve e rápido; cabe até na partição padrão)
// 1 = COM Wi-Fi/API (precisa de Partition Scheme "Huge APP" e mais memória no PC)
#define USAR_API 0

#if USAR_API
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#endif

// ===================== PINOS =====================
// Rodas (L298N #1)
#define ENA 5
#define IN1 6
#define IN2 7
#define IN3 8
#define IN4 9
#define ENB 10

// Garfo (L298N #2, canal A, jumper no ENA)
#define GARFO_IN1 3
#define GARFO_IN2 4
#define GARFO_ENA -1      // -1 = jumper; ou um GPIO livre (fica em HIGH)

// Fins de curso do garfo (-1 = não instalados)
#define FIM_TOPO -1
#define FIM_BASE -1

// Chave de ENCAIXE do palete (micro chave no fundo do garfo, contato NA para o GND).
// Fecha quando o palete encosta no fundo do garfo = encaixe confirmado.
// Use o GPIO 2 (único livre). -1 = sem chave (encaixe só por tempo).
// GPIO 2 é pino de boot: a chave precisa estar SOLTA ao ligar o ESP32 (normal: sem palete).
#define SENSOR_ENCAIXE -1

// Sensores de linha (D0 dos TCRT5000)
#define SENSOR_ESQ 0
#define SENSOR_DIR 20

// Ultrassom HC-SR04
#define TRIG 1
#define ECHO 21           // com divisor de tensão!

// ===================== RODAS =====================
const bool INVERTE_ESQ = false;      // roda girando ao contrário? troque para true
const bool INVERTE_DIR = false;
// Motores trocados de lado (o motor da L298N "esquerda" é a roda DIREITA)?
// Sintoma: vira para o lado errado no automático e no app. true = corrige no código.
const bool TROCAR_LADOS = true;

// Joystick do APP invertido? Corrige aqui (não precisa gerar o app de novo)
const bool JOYSTICK_INVERTE_X = true;   // esquerda <-> direita
const bool JOYSTICK_INVERTE_Y = true;  // frente <-> ré
const int  PWM_FREQ = 1000;
const int  PWM_RES  = 8;             // 0..255
#if ESP_ARDUINO_VERSION_MAJOR < 3
const int CANAL_A = 0;
const int CANAL_B = 1;
#endif

int velocidade = 130;                // velocidade máxima no manual (0..255)
const int VEL_CURVA  = 120;           // % da velocidade nas curvas
const int ZONA_MORTA = 8;            // % do joystick ignorado perto do centro
const int PWM_MINIMO = 70;           // PWM mínimo para o motor vencer o atrito
const unsigned long FAILSAFE_JOYSTICK_MS = 500;

// ===================== GARFO =====================
const bool INVERTE_GARFO = true;                 // sobe/desce trocados? inverta
const unsigned long TEMPO_MAX_GARFO_MS = 4000;   // comandos de um toque (C/X, BASE)
const unsigned long TEMPO_MAX_GARFO_APP_MS = 0;  // slider do app (0 = sem limite)
const int ZONA_MORTA_GARFO = 15;

// ===================== MODO AUTÔNOMO =====================
// Seguidor de linha
const bool LINHA_E_HIGH = true;        // faixa preta = HIGH (troque se estiver invertido)
const int  VEL_LINHA         = 120;    // PWM andando reto
const int  VEL_LINHA_EXTERNA = 130;    // roda de fora da curva
const int  VEL_LINHA_INTERNA = -100;   // roda de dentro (negativo = ré -> gira mais no lugar)
// Depois que o sensor sai do preto, continua virando mais um pouco (não "passa reto")
const unsigned long CONTINUAR_CURVA_MS = 80;

// ---------- CURVAS DE 90° ----------
// true  = sensor de um lado viu a linha -> PARA, avança um pouco e GIRA 90° para aquele lado
// false = correção contínua (vira suave enquanto o sensor vê a linha)
const bool CURVAS_90 = true;
const unsigned long TEMPO_CONFIRMA_CANTO_MS = 40;  // o sensor precisa ver o preto por esse tempo
const unsigned long AVANCO_ANTES_GIRO_MS = 250;    // anda para o eixo das rodas ficar sobre o canto
const int  VEL_GIRO_90 = 140;                      // PWM do giro no lugar
// Como saber que girou 90°:
//   false = pelos sensores: gira até a linha passar por um sensor e ficar ENTRE os dois
//   true  = por tempo fixo (TEMPO_GIRO_90_MS) — cronometre quanto leva para girar 90°
const bool GIRO_90_POR_TEMPO = true;
// TEMPO para girar 90°: calibre com o comando "Q700" (gira 700 ms para a esquerda) e
// vá ajustando o número até dar 90° certinho. Depois coloque o valor aqui.
const unsigned long TEMPO_GIRO_90_MS     = 700;
const unsigned long TEMPO_GIRO90_MIN_MS  = 150;   // ignora os sensores no começo do giro
const unsigned long TEMPO_GIRO90_MAX_MS  = 2500;  // segurança: para de girar depois disso

// Aproximação do palete: 2 margens
//   DIST_DESACELERAR_M  -> viu algo: reduz a velocidade
//   DIST_OBSTACULO_M    -> para (com FREIO ativo) e começa a confirmar o palete
const float DIST_DESACELERAR_M = 0.30;  // começa a reduzir a velocidade
const int   FATOR_LENTO_PCT    = 45;   // % da velocidade na zona de desaceleração (mais lento = para mais certo)
const unsigned long TEMPO_FREIO_MS = 150;  // freio ativo (motores em curto pela L298N)
const unsigned long TEMPO_CONFIRMA_MARCA_MS = 20;    // os dois no preto por esse tempo = marca
const unsigned long TEMPO_IGNORAR_MARCA_MS  = 1500;  // ignora marcas no início de cada trecho

// Ponto A: palete
const unsigned long TEMPO_CONFIRMA_PALETE_MS = 5000; // obstáculo parado por esse tempo = palete
// Regra: obstáculo na frente por 10 s SEGUIDOS = palete.
//        Se ele sair da frente antes dos 10 s, não era palete: continua a rota.
// (Opcional) TOLERANCIA_PALETE_M > 0: se a distância variar mais que isso, recomeça a contagem.
const float TOLERANCIA_PALETE_M = 0;                   // 0 = desligado (só presença conta)
const unsigned long PAUSA_ANTES_ENCAIXE_MS   = 300;   // garfo assenta antes de avançar

// ---------- POSIÇÃO DO GARFO (estimada por tempo, sem sensor de posição) ----------
// O ESP32 soma o tempo que o garfo sobe e desce (também no MANUAL) e sabe onde ele está.
// Unidade: "ms de subida". 0 = final embaixo | CURSO_GARFO_MS = final em cima.
const unsigned long CURSO_GARFO_MS   = 3500;  // cronometre: tempo para SUBIR do final até em cima
const float         FATOR_DESCIDA    = 1.3;   // descer é mais rápido: 1 s descendo = 1,3 s de subida
const unsigned long FOLGA_FINAL_MS   = 200;   // ao ir até o final, força só um pouquinho a mais

// ---------- PONTO DE VIAGEM (descoberto pelo ULTRASSOM) ----------
// Ao entrar no AUTO (com a frente LIVRE):
//   - garfo já na frente do sensor -> SOBE até sair da frente
//   - senão -> DESCE até ficar na frente do sensor e depois SOBE até sair
//   - (se descer até o final sem aparecer, sobe até aparecer e depois até sair)
// O ponto de viagem é logo ACIMA do feixe do sensor (+ MARGEM_VIAGEM_MS).
const float DIST_GARFO_NO_SENSOR_M = 0.10;   // leitura abaixo disso = garfo na frente do sensor
const unsigned long MARGEM_VIAGEM_MS = 1100;  // sobe mais depois de sair do feixe (aumente p/ subir mais)

// Movimentos do garfo a partir do PONTO DE VIAGEM (por tempo — cronometre o seu):
const unsigned long TEMPO_DESCER_VIAGEM_CHAO_MS = 1500; // descer do ponto de viagem até o chão (aumente p/ descer mais)
const unsigned long EXTRA_DESCIDA_ENCAIXE_MS    = 1000;  // no PALETE (ponto A) desce mais esse tempo (aumente p/ descer mais)
const unsigned long TEMPO_SUBIR_CHAO_VIAGEM_MS  = 900; // subir do chão até o ponto de viagem
// (se a busca do ponto de viagem passar pelo chão, ela MEDE esse tempo sozinha e usa o medido)
const unsigned long EXTRA_SUBIDA_COM_PALETE_MS  = 1100; // com peso o garfo sobe mais devagar (aumente p/ subir mais)
// Ao levantar o palete ele sobe: chão->viagem + o que desceu A MAIS no encaixe
// (EXTRA_DESCIDA_ENCAIXE_MS x FATOR_DESCIDA) + EXTRA_SUBIDA_COM_PALETE_MS.
// No ponto B ele desce na mesma proporção, para o palete chegar no chão.
// Ao ligar o ESP32 ele não sabe onde o garfo está: considera EMBAIXO.
// Ligue com o garfo embaixo, ou envie "GZ" (garfo embaixo) / "GT" (garfo em cima) para corrigir.
const unsigned long POSICAO_INICIAL_MS = 0;

// ---------- ENCAIXE: QUANTO ANDAR ----------
// Ao identificar o palete, o ultrassom mede a distância EXATA até ele (mediana de 9 leituras).
//   quanto avançar = distância medida + EXTRA_ENCAIXE_CM
//   Ex.: palete a 5,0 cm -> anda 5,3 cm
// O avanço é feito em PULSOS curtos (bem devagar), sabendo quantos cm cada pulso anda.
//
// CM_POR_PULSO: calibre com os comandos K e J (veja no topo): "K20" dá 20 pulsos,
//   meça com a régua quantos cm andou e envie "J7.5" -> ele responde o CM_POR_PULSO.
//   Quanto MENOR o cm por pulso, mais exato o avanço (diminua PULSO_LIGADO_MS).
const float EXTRA_ENCAIXE_CM = 0.3;
const float CM_POR_PULSO     = 0.50;   // ESTIMADO p/ pulso de 220 ms - CALIBRE com K20 / J<cm>!
// TODOS os pulsos têm a MESMA duração (PULSO_LIGADO_MS). Só a QUANTIDADE muda:
//   pulsos = (distância + EXTRA_ENCAIXE_CM) / CM_POR_PULSO   (no máximo 20)
//   Ex. (1 cm por pulso): palete a 5 cm -> 5 pulsos | a 12 cm -> 12 | a 20 cm -> 20
// 20 pulsos precisam cobrir a distância do palete (~20 cm), por isso o pulso é
// mais longo (220 ms ≈ 1 cm). Distância máxima que encaixa = 20 x CM_POR_PULSO.
// Depois de mudar PULSO_LIGADO_MS, CALIBRE de novo: "K20", meça, "J<cm>".
const int   MAX_PULSOS_ENCAIXE = 20;
const int   VEL_ENCAIXE = 120;                        // força de cada pulso (forte o bastante para sair do lugar)
const unsigned long PULSO_LIGADO_MS  = 100;           // duração FIXA de cada pulso
const unsigned long PULSO_PARADO_MS  = 120;           // aumente para ir mais devagar
const int   PULSOS_EXTRA_MAX = 10;   // com chave de encaixe: pulsos a mais esperando a chave fechar

// Transporte até o ponto B
// O palete no garfo pode aparecer no ultrassom: leituras abaixo disso são o próprio palete
const float DIST_CARGA_PROPRIA_M = 0.10;   // menor que DIST_OBSTACULO_M
const bool  VERIFICAR_OBSTACULO_COM_CARGA = true;     // false se o palete tapar o sensor

// Ponto B: descarga
const int  VEL_RECUO = 120;                           // PWM da ré para soltar o palete
const unsigned long TEMPO_RECUO_MS            = 900;  // quanto tempo dá ré

// Giro de 180° (no ponto B)
const bool GIRO_PARA_DIREITA = true;   // sentido do giro no lugar
const int  VEL_GIRO = 150;
const unsigned long TEMPO_GIRO_MIN_MS = 700;   // gira "às cegas" antes de procurar a linha
const unsigned long TEMPO_GIRO_MAX_MS = 6000;  // se não achar a linha nesse tempo, desiste
const bool GIRAR_NA_ORIGEM = true;

// Contagem de marcas (faixas cruzando a linha, cruzamentos de linhas também contam!)
// Ponto B = N-ésima marca depois do ponto A | Origem = N-ésima marca depois do giro no B
const int MARCAS_ATE_B      = 1;
const int MARCAS_ATE_ORIGEM = 1;

// Reserva por DISTÂNCIA (estimada): se > 0, considera que chegou mesmo sem ver a marca.
// Meça na pista com uma trena. 0 = só pela marca.
const float DIST_PALETE_ATE_B_M     = 0;
const float DIST_B_ATE_ORIGEM_M     = 0;
// Segurança: se andar mais que isso sem achar o destino, PARA (não anda infinitamente)
const float DIST_MAX_TRECHO_M       = 4.0;  // na origem gira 180° e fica virada para a pista (pronta para o próximo ciclo)

// Geral
const bool PARAR_AUTO_AO_DESCONECTAR = false;  // false = continua a missão sem o celular
const bool AUTO_AO_LIGAR = false;              // true = já começa no autônomo ao ligar
const unsigned long ESPERA_INICIO_MS = 3000;   // espera antes de começar (AUTO_AO_LIGAR)
const bool MOSTRAR_SENSORES = true;            // mostra no Serial/app quando os sensores mudam

// ===================== ULTRASSOM =====================
const float VEL_SOM_M_S      = 343.0;
const float DIST_OBSTACULO_M = 0.20;   // abaixo disso: obstáculo (para / palete)
const float HISTERESE_M      = 0.05;   // libera só acima de 0,25 m (evita liga/desliga)
const unsigned long ULTRASSOM_TIMEOUT_US   = 5000;   // ~85 cm de alcance (cada leitura trava no máx. 5 ms)
const unsigned long INTERVALO_ULTRASSOM_MS = 15;     // ~65 leituras por segundo (mínimo seguro do HC-SR04 ~10 ms)
// Margem de frenagem: ANDANDO PARA A FRENTE ela já considera obstáculo a
// DIST_OBSTACULO_M + MARGEM_FREIO_M (ex.: 24 cm), porque o robô ainda desliza
// alguns cm depois de frear. Assim ela PARA perto dos 20 cm, e não em cima do palete.
// Se ainda passar do ponto: aumente (0.06, 0.08). Se parar longe demais: diminua.
const float MARGEM_FREIO_M = 0.04;
// Detecção rápida: 2 leituras SEGUIDAS abaixo do limite já contam como obstáculo
// (sem esperar a mediana de 3). Evita que ela passe do ponto de parada.

// ===================== RPM ESTIMADO (sem sensor) =====================
const float DIAMETRO_RODA_CM = 6.5;                      // meça a sua roda
const int   CAL_N = 5;
const int   CAL_PWM[CAL_N] = {  0,  70, 120, 180, 255 };
const float CAL_RPM[CAL_N] = {  0,  40,  90, 140, 190 };  // calibre com P/M
const float TAU_MOTOR_S  = 0.25;
const unsigned long CAL_TEMPO_MS = 3000;
const unsigned long INTERVALO_TELEMETRIA_BLE_MS = 500;

// ===================== WI-FI / API =====================
#if USAR_API
const char* WIFI_SSID  = "NOME_DA_REDE";     // <-- troque (Wi-Fi 2.4 GHz)
const char* WIFI_SENHA = "SENHA_DA_REDE";    // <-- troque
const char* API_URL    = "https://api-empilhadeira.onrender.com/api/telemetria";
const int   EMPILHADEIRA_ID = 1;
const unsigned long INTERVALO_API_MS = 2000;
#endif

// ===================== BLE (Nordic UART Service) =====================
#define NOME_BLE      "EMPILHADEIRA-BLE"
#define SERVICE_UUID  "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define RX_UUID       "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define TX_UUID       "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

BLEServer*         servidor = nullptr;
BLECharacteristic* txChar   = nullptr;
volatile bool conectado       = false;
bool          estavaConectado = false;

portMUX_TYPE  travaComando = portMUX_INITIALIZER_UNLOCKED;
volatile bool temComando   = false;
char          comandoBuf[64];

// Comandos de palavra inteira (tratados à parte para não virarem letras soltas)
volatile bool pedirBase   = false;
volatile bool pedirParar  = false;
volatile bool pedirLinha  = false;
volatile bool pedirManual = false;
volatile bool pedirTeste  = false;

bool          modoJoystick     = false;
unsigned long ultimoJoystickMs = 0;

// ===================== ESTADO GERAL =====================
enum Modo { MODO_MANUAL, MODO_AUTO };
Modo modo = MODO_MANUAL;

// Etapas do modo autônomo
enum Etapa {
  E_VIAGEM_INICIO,         // espera leituras do ultrassom e decide sobe/desce
  E_VIAGEM_DESCENDO_ACHAR, // desce até o garfo aparecer na frente do sensor
  E_VIAGEM_SUBINDO_ACHAR,  // (garfo estava abaixo do feixe) sobe até aparecer
  E_VIAGEM_SUBINDO_SAIR,   // sobe até o garfo sair da frente do sensor = ponto de viagem
  E_INDO_A,               // origem -> ponto A, seguindo a linha
  E_CONFIRMANDO_PALETE,   // obstáculo: confirma se é o palete (parado)
  E_MEDINDO_PALETE,       // parado, garfo ainda em cima: mede a distância até o palete
  E_BAIXANDO_GARFO_A,     // desce o garfo na frente do palete
  E_ENCAIXANDO,           // anda um pouco para encaixar o garfo
  E_LEVANTANDO_PALETE,    // sobe o garfo com o palete
  E_LEVANDO_B,            // ponto A -> ponto B, seguindo a linha
  E_BAIXANDO_GARFO_B,     // descarrega o palete no ponto B
  E_RECUANDO,             // ré para soltar o palete
  E_SUBINDO_GARFO_VIAGEM, // garfo de volta à altura de viagem
  E_GIRANDO,              // gira 180° até reencontrar a linha
  E_VOLTANDO_ORIGEM,      // ponto B -> origem, seguindo a linha
  E_ESPERANDO_LIVRE       // obstáculo no caminho: espera liberar
};
// Resultado do encaixe (declarado aqui em cima por causa da IDE Arduino)
enum ResultadoEncaixe { ENC_OK_CALCULO, ENC_OK_CHAVE, ENC_FALHA, ENC_CANCELADO };

Etapa etapa = E_INDO_A;
Etapa etapaAposObstaculo = E_INDO_A;   // para onde volta depois de E_ESPERANDO_LIVRE
unsigned long inicioEtapaMs = 0;
unsigned long inicioTrechoMs = 0;  // início da ida ou da volta (para ignorar marcas no começo)
bool  ignorarObstaculo = false;
int   fatorLinhaPct = 100;
float odoInicioTrechoCm = 0;       // distância estimada no início do trecho atual
float distPaleteM = 0;             // distância medida até o palete (média na confirmação)
int   pulsosNecessarios = 0;       // pulsos calculados para encaixar
int   pulsosEncaixe = 0;            // pulsos dados no último encaixe
float posGarfoMs = POSICAO_INICIAL_MS;  // posição estimada do garfo (ms de subida)
bool  garfoChegou = false;              // usado nas etapas que levam o garfo a uma altura
unsigned long saiuFeixeMs = 0;           // quando o garfo saiu da frente do sensor
unsigned long subirChaoViagemMs = TEMPO_SUBIR_CHAO_VIAGEM_MS;  // pode ser medido na busca
unsigned long inicioSubidaChaoMs = 0;    // != 0 quando a busca começou a subir a partir do chão


volatile bool  linhaEsq = false, linhaDir = false;   // true = sensor no preto
volatile float distanciaM = -1;                       // -1 = sem eco
volatile bool  obstaculoPerto = false;
// Garfo na frente do sensor? (com folga de 2 cm para "saiu", evita liga/desliga)
bool garfoNoSensor()  { return distanciaM > 0 && distanciaM < DIST_GARFO_NO_SENSOR_M; }
bool sensorLivre()    { return distanciaM < 0 || distanciaM > DIST_GARFO_NO_SENSOR_M + 0.02; }

int            pwmEsqAtual = 0, pwmDirAtual = 0;      // PWM com sinal
volatile float rpmEsq = 0, rpmDir = 0;
float          distanciaPercorridaCm = 0;
int            ultimoPwmCal = 0;

// ===================== MOTORES DAS RODAS =====================
void escreverPWM(int pino, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pino, duty);
#else
  ledcWrite(pino == ENA ? CANAL_A : CANAL_B, duty);
#endif
}

void motorEsquerdo(int vel) {
  vel = constrain(vel, -255, 255);
  pwmEsqAtual = vel;
  if (INVERTE_ESQ) vel = -vel;
  if (vel > 0)      { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);  }
  else if (vel < 0) { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
  else              { digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW);  }
  escreverPWM(ENA, abs(vel));
}

void motorDireito(int vel) {
  vel = constrain(vel, -255, 255);
  pwmDirAtual = vel;
  if (INVERTE_DIR) vel = -vel;
  if (vel > 0)      { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);  }
  else if (vel < 0) { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); }
  else              { digitalWrite(IN3, LOW);  digitalWrite(IN4, LOW);  }
  escreverPWM(ENB, abs(vel));
}

// Todo movimento das rodas passa por aqui.
// No AUTÔNOMO, com obstáculo na frente, bloqueia qualquer movimento PARA A FRENTE.
// No MANUAL não há restrição de obstáculo.
void mover(int esq, int dir) {
  if (modo == MODO_AUTO && obstaculoPerto && !ignorarObstaculo && esq + dir > 0) { esq = 0; dir = 0; }
  if (TROCAR_LADOS) { int t = esq; esq = dir; dir = t; }
  motorEsquerdo(esq);
  motorDireito(dir);
}

void parar()    { mover(0, 0); }

// Freio ativo: as duas entradas em HIGH com o EN ligado colocam o motor em curto
// pela L298N, e ele para na hora em vez de "deslizar".
void frear() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH);
  escreverPWM(ENA, 255);
  escreverPWM(ENB, 255);
  pwmEsqAtual = 0; pwmDirAtual = 0;
  delay(TEMPO_FREIO_MS);
  parar();
}
void frente()   { mover( velocidade,  velocidade); }
void tras()     { mover(-velocidade, -velocidade); }
void esquerda() { int v = velocidade * VEL_CURVA / 100; mover(-v,  v); }
void direita()  { int v = velocidade * VEL_CURVA / 100; mover( v, -v); }

// ===================== ENVIO PARA O CELULAR =====================
void enviar(const String& msg) {
  Serial.println(msg);
  if (conectado && txChar) {
    txChar->setValue((uint8_t*)msg.c_str(), msg.length());
    txChar->notify();
  }
}

// ===================== RPM / VELOCIDADE ESTIMADOS =====================
float rpmDaTabela(int pwm) {
  int p = abs(pwm);
  if (p < CAL_PWM[1]) return 0;
  float rpm = CAL_RPM[CAL_N - 1];
  for (int i = 1; i < CAL_N; i++) {
    if (p <= CAL_PWM[i]) {
      float t = float(p - CAL_PWM[i - 1]) / (CAL_PWM[i] - CAL_PWM[i - 1]);
      rpm = CAL_RPM[i - 1] + t * (CAL_RPM[i] - CAL_RPM[i - 1]);
      break;
    }
  }
  return pwm < 0 ? -rpm : rpm;
}

float rpmParaCmS(float rpm) { return rpm / 60.0 * PI * DIAMETRO_RODA_CM; }

void atualizarVelocidade() {
  static unsigned long antes = millis();
  unsigned long agora = millis();
  float dt = (agora - antes) / 1000.0;
  antes = agora;
  if (dt <= 0) return;

  float k = 1.0 - exp(-dt / TAU_MOTOR_S);
  rpmEsq += (rpmDaTabela(pwmEsqAtual) - rpmEsq) * k;
  rpmDir += (rpmDaTabela(pwmDirAtual) - rpmDir) * k;
  distanciaPercorridaCm += fabs(rpmParaCmS((rpmEsq + rpmDir) / 2.0)) * dt;
}

void enviarTelemetriaBLE() {
  static unsigned long ultimo = 0;
  if (!conectado || !txChar || millis() - ultimo < INTERVALO_TELEMETRIA_BLE_MS) return;
  ultimo = millis();
  char msg[48];
  snprintf(msg, sizeof(msg), "V:%d,%d,%.1f,%.0f",
           (int)roundf(rpmEsq), (int)roundf(rpmDir),
           rpmParaCmS((rpmEsq + rpmDir) / 2.0), distanciaPercorridaCm);
  txChar->setValue((uint8_t*)msg, strlen(msg));
  txChar->notify();
}

// ===================== GARFO =====================
int  estadoGarfo  = 0;        // 1 sobe, -1 desce, 0 parado (freado)
bool garfoAuto    = false;    // descendo sozinho até a base (BASE)
bool garfoTravado = false;
bool garfoPeloApp = false;    // movimento vindo do slider (contínuo)
unsigned long inicioGarfoMs = 0;

bool noTopo() { return FIM_TOPO >= 0 && digitalRead(FIM_TOPO) == LOW; }
bool naBase() { return FIM_BASE >= 0 && digitalRead(FIM_BASE) == LOW; }

void acionarGarfo(int dir) {
  int d = INVERTE_GARFO ? -dir : dir;
  if (d > 0)      { digitalWrite(GARFO_IN1, HIGH); digitalWrite(GARFO_IN2, LOW);  }
  else if (d < 0) { digitalWrite(GARFO_IN1, LOW);  digitalWrite(GARFO_IN2, HIGH); }
  else            { digitalWrite(GARFO_IN1, HIGH); digitalWrite(GARFO_IN2, HIGH); } // freio
}

void moverGarfo(int dir) {
  if (estadoGarfo == dir) return;
  estadoGarfo = dir;
  inicioGarfoMs = millis();
  acionarGarfo(dir);
  Serial.println(dir > 0 ? "GARFO: subindo" : "GARFO: descendo");
}

// Atualiza a posição estimada do garfo (chamada a cada volta do loop)
void atualizarPosGarfo() {
  static unsigned long antes = millis();
  unsigned long agora = millis();
  unsigned long dt = agora - antes;
  antes = agora;
  if (estadoGarfo == 1)       posGarfoMs += dt;
  else if (estadoGarfo == -1) posGarfoMs -= dt * FATOR_DESCIDA;
  if (posGarfoMs < 0) posGarfoMs = 0;
  if (posGarfoMs > CURSO_GARFO_MS) posGarfoMs = CURSO_GARFO_MS;
  if (naBase()) posGarfoMs = 0;                 // com chaves, a posição se corrige sozinha
  if (noTopo()) posGarfoMs = CURSO_GARFO_MS;
}

int garfoPct() { return (int)(posGarfoMs * 100.0 / CURSO_GARFO_MS + 0.5); }

void pararGarfo();

// Leva o garfo até "alvo" (ms de subida). Chame a cada loop; devolve true quando chegou.
// alvo 0 = final embaixo | alvo >= CURSO_GARFO_MS = final em cima (força FOLGA_FINAL_MS a mais).
bool garfoIrPara(long alvo) {
  static unsigned long inicioFolgaMs = 0;
  long pos = (long)posGarfoMs;
  bool final = alvo <= 0 || alvo >= (long)CURSO_GARFO_MS;

  if (final) {
    bool embaixo = alvo <= 0;
    if (embaixo ? naBase() : noTopo()) { pararGarfo(); inicioFolgaMs = 0; return true; }
    bool chegou = embaixo ? pos <= 0 : pos >= (long)CURSO_GARFO_MS;
    if (chegou) {
      if (inicioFolgaMs == 0) inicioFolgaMs = millis();
      if (millis() - inicioFolgaMs >= FOLGA_FINAL_MS) { pararGarfo(); inicioFolgaMs = 0; return true; }
    } else {
      inicioFolgaMs = 0;
    }
    moverGarfo(embaixo ? -1 : 1);
    return false;
  }

  if (labs(pos - alvo) <= 40) { pararGarfo(); return true; }
  moverGarfo(pos < alvo ? 1 : -1);
  return false;
}

void pararGarfo() {
  garfoAuto = false;
  if (estadoGarfo != 0) {
    estadoGarfo = 0;
    acionarGarfo(0);
    Serial.println("GARFO: parado (freio)");
  }
}

void subirGarfo() {
  garfoAuto = false; garfoPeloApp = false;
  if (noTopo()) { enviar("Garfo ja esta no TOPO"); return; }
  moverGarfo(1);
  enviar("Garfo subindo");
}

void descerGarfo() {
  garfoAuto = false; garfoPeloApp = false;
  if (naBase()) { enviar("Garfo ja esta na BASE"); return; }
  moverGarfo(-1);
  enviar("Garfo descendo");
}

void garfoParaBase() {
  if (naBase()) { pararGarfo(); enviar("Garfo ja esta na BASE"); return; }
  garfoTravado = false; garfoPeloApp = false;
  moverGarfo(-1);
  garfoAuto = true;
  enviar("Garfo voltando para a BASE");
}

// Slider do app: g = -100 (desce) .. 100 (sobe). Anda enquanto o slider estiver fora do centro.
void garfoApp(int g) {
  if (garfoAuto) {
    if (abs(g) < ZONA_MORTA_GARFO) return;
    garfoAuto = false;
  }
  if (abs(g) < ZONA_MORTA_GARFO) { garfoTravado = false; pararGarfo(); return; }
  if (garfoTravado) return;

  garfoPeloApp = true;
  if (g > 0) { if (noTopo()) { pararGarfo(); return; } moverGarfo(1); }
  else       { if (naBase()) { pararGarfo(); return; } moverGarfo(-1); }
}

void vigiarGarfo() {
  if (estadoGarfo == 1 && noTopo())  { pararGarfo(); enviar("Garfo no TOPO"); }
  if (estadoGarfo == -1 && naBase()) { pararGarfo(); enviar("Garfo na BASE"); }

  unsigned long limite;
  if (modo == MODO_AUTO) limite = 0;                    // as etapas controlam o tempo
  else if (garfoPeloApp) limite = TEMPO_MAX_GARFO_APP_MS;
  else if (garfoAuto) limite = TEMPO_MAX_GARFO_MS * 2;
  else                limite = TEMPO_MAX_GARFO_MS;

  if (estadoGarfo != 0 && limite > 0 && millis() - inicioGarfoMs > limite) {
    pararGarfo();
    garfoTravado = true;
    enviar("Garfo parado por tempo");
  }
}

// ===================== SENSORES =====================
bool lerLinha(int pino) {
  bool alto = digitalRead(pino) == HIGH;
  return LINHA_E_HIGH ? alto : !alto;
}

// Uma leitura do HC-SR04 em metros (-1 = sem eco)
float lerUltrassom() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long dur = pulseIn(ECHO, HIGH, ULTRASSOM_TIMEOUT_US);
  if (dur == 0) return -1;
  return (dur / 1000000.0) * VEL_SOM_M_S / 2.0;
}

float mediana3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

void atualizarSensores() {
  linhaEsq = lerLinha(SENSOR_ESQ);
  linhaDir = lerLinha(SENSOR_DIR);

  // Feedback: avisa quando algum sensor de linha muda (no máximo a cada 100 ms)
  static bool repEsq = false, repDir = false, primeira = true;
  static unsigned long ultimoRep = 0;
  if (MOSTRAR_SENSORES && (primeira || linhaEsq != repEsq || linhaDir != repDir) &&
      millis() - ultimoRep >= 100) {
    primeira = false;
    repEsq = linhaEsq; repDir = linhaDir;
    ultimoRep = millis();
    enviar(String("SENSORES: ESQ=") + (linhaEsq ? "PRETO" : "claro") +
           "  DIR=" + (linhaDir ? "PRETO" : "claro"));
  }

  static unsigned long ultimo = 0;
  static float hist[3] = { -1, -1, -1 };
  static int idx = 0;
  if (millis() - ultimo < INTERVALO_ULTRASSOM_MS) return;
  ultimo = millis();

  static float anterior = -1;
  float bruta = lerUltrassom();
  hist[idx] = bruta;
  idx = (idx + 1) % 3;
  float m = mediana3(hist[0], hist[1], hist[2]);
  distanciaM = m;

  // Rápido: 2 leituras seguidas abaixo do limite -> obstáculo na hora
  // Andando para a frente: limite maior (margem para frear a tempo)
  bool andandoFrente  = pwmEsqAtual + pwmDirAtual > 0;
  float limiteEntrada = DIST_OBSTACULO_M + (andandoFrente ? MARGEM_FREIO_M : 0);
  float limiteSaida   = DIST_OBSTACULO_M + MARGEM_FREIO_M + HISTERESE_M;

  bool rapido = bruta > 0 && bruta < limiteEntrada &&
                anterior > 0 && anterior < limiteEntrada;
  anterior = bruta;
  if (rapido && (distanciaM < 0 || bruta < distanciaM)) distanciaM = bruta;

  bool antes = obstaculoPerto;
  if (rapido || (m > 0 && m < limiteEntrada)) obstaculoPerto = true;
  else if (m < 0 || m > limiteSaida) obstaculoPerto = false;

  if (obstaculoPerto && !antes) {
    enviar("OBSTACULO a " + String(m, 2) + " m - frente bloqueada");
  } else if (!obstaculoPerto && antes) {
    enviar("Caminho livre");
  }
}

// ===================== MODOS =====================
void pararTudo() {
  bool estavaAuto = (modo == MODO_AUTO);
  modo = MODO_MANUAL;
  ignorarObstaculo = false;
  parar();
  pararGarfo();
  if (estavaAuto) enviar("MODO MANUAL: parada geral");
}

void mudarEtapa(Etapa nova, const String& msg) {
  etapa = nova;
  saiuFeixeMs = 0;
  inicioEtapaMs = millis();
  enviar("AUTO: " + msg);
}

void iniciarAuto() {
  pedirTeste = false;
  ignorarObstaculo = false;
  pararGarfo();
  parar();
  modo = MODO_AUTO;
  fatorLinhaPct = 100;
  garfoChegou = false;
  inicioSubidaChaoMs = 0;
  mudarEtapa(E_VIAGEM_INICIO, "MODO AUTONOMO - procurando o ponto de viagem do garfo (frente livre!)");
}

void pararAuto(const char* motivo) {
  if (modo != MODO_AUTO) return;
  modo = MODO_MANUAL;
  ignorarObstaculo = false;
  parar();
  pararGarfo();
  enviar(String("MODO MANUAL: ") + motivo);
}

void sairDoAutomatico() { pararAuto("comando manual"); }

// Canto de 90°: freia, avança um pouco e gira no lugar para o lado indicado (1 esq, 2 dir)
void girar90(int lado) {
  enviar(lado == 1 ? "LINHA: canto a ESQUERDA - girando 90 graus"
                   : "LINHA: canto a DIREITA - girando 90 graus");
  frear();

  // Avança até o eixo das rodas ficar sobre o canto
  if (AVANCO_ANTES_GIRO_MS > 0) {
    unsigned long t0 = millis();
    while (millis() - t0 < AVANCO_ANTES_GIRO_MS) {
      if (pedirParar || modo != MODO_AUTO) { parar(); return; }
      mover(VEL_LINHA, VEL_LINHA);
      delay(5);
    }
    frear();
  }

  // Gira no lugar
  unsigned long t0 = millis();
  bool viuLinha = false;
  for (;;) {
    if (pedirParar || modo != MODO_AUTO) { parar(); return; }
    if (lado == 1) mover(-VEL_GIRO_90, VEL_GIRO_90);
    else           mover(VEL_GIRO_90, -VEL_GIRO_90);
    unsigned long t = millis() - t0;

    if (GIRO_90_POR_TEMPO) {
      if (t >= TEMPO_GIRO_90_MS) break;
    } else {
      bool e2 = lerLinha(SENSOR_ESQ), d2 = lerLinha(SENSOR_DIR);
      if (t >= TEMPO_GIRO90_MIN_MS) {
        if (!viuLinha) { if (e2 || d2) viuLinha = true; }   // a linha passou por um sensor
        else if (!e2 && !d2) break;                         // agora está entre os dois
      }
      if (t >= TEMPO_GIRO90_MAX_MS) { enviar("LINHA: giro de 90 graus pelo tempo maximo"); break; }
    }
    delay(2);
  }
  frear();
  linhaEsq = lerLinha(SENSOR_ESQ);
  linhaDir = lerLinha(SENSOR_DIR);
}

// Um passo do seguidor de linha (dois sensores, um de cada lado da faixa).
// Retorna true quando encontra uma MARCA (os dois no preto) e pararNaMarca = true.
bool seguirLinhaPasso(bool pararNaMarca) {
  static unsigned long inicioMarcaMs = 0;
  bool e = linhaEsq, d = linhaDir;

  static bool marcaJaContada = false;  // evita contar a mesma marca duas vezes

  if (e && d) {
    if (inicioMarcaMs == 0) inicioMarcaMs = millis();
    bool confirmada = millis() - inicioMarcaMs >= TEMPO_CONFIRMA_MARCA_MS;
    bool liberada   = millis() - inicioTrechoMs > TEMPO_IGNORAR_MARCA_MS;
    mover(VEL_LINHA * fatorLinhaPct / 100, VEL_LINHA * fatorLinhaPct / 100);  // passa reto pela marca
    if (pararNaMarca && confirmada && liberada && !marcaJaContada) {
      marcaJaContada = true;
      return true;                     // avisa: achou uma marca nova
    }
    return false;
  }
  inicioMarcaMs = 0;
  marcaJaContada = false;              // saiu da marca

  static int ultimaAcao = -1;          // 0 reto, 1 esquerda, 2 direita
  static int curvaAtual = 0;           // curva em andamento (1 esq, 2 dir)
  static unsigned long fimCurvaMs = 0; // quando o sensor saiu do preto
  int acao;
  int reto = max(PWM_MINIMO, VEL_LINHA * fatorLinhaPct / 100);
  int ext  = max(PWM_MINIMO, VEL_LINHA_EXTERNA * fatorLinhaPct / 100);
  // Roda de dentro: nunca abaixo do PWM mínimo (senão ela nem gira e a curva fica aberta)
  int inte = VEL_LINHA_INTERNA * fatorLinhaPct / 100;
  if (inte < 0) inte = -max(PWM_MINIMO, -inte);
  else if (inte > 0) inte = max(PWM_MINIMO, inte);

  // Modo curvas de 90°: um sensor só no preto (confirmado) = canto -> gira 90°
  if (CURVAS_90) {
    static int ladoVisto = 0;
    static unsigned long inicioLadoMs = 0;
    if (e != d) {
      int lado = e ? 1 : 2;
      if (lado != ladoVisto) { ladoVisto = lado; inicioLadoMs = millis(); }
      if (millis() - inicioLadoMs >= TEMPO_CONFIRMA_CANTO_MS) {
        ladoVisto = 0;
        girar90(lado);
        return false;
      }
      mover(reto, reto);               // segue reto enquanto confirma
      return false;
    }
    ladoVisto = 0;
    mover(reto, reto);                 // os dois no claro: linha no meio, reto
    if (MOSTRAR_SENSORES && ultimaAcao != 0) { ultimaAcao = 0; Serial.println("LINHA: reto"); }
    return false;
  }

  if (e)      { curvaAtual = 1; fimCurvaMs = 0; }
  else if (d) { curvaAtual = 2; fimCurvaMs = 0; }
  else if (curvaAtual != 0) {          // os dois no claro logo depois de uma curva
    if (fimCurvaMs == 0) fimCurvaMs = millis();
    if (millis() - fimCurvaMs >= CONTINUAR_CURVA_MS) curvaAtual = 0;
  }

  if (curvaAtual == 1)      { mover(inte, ext);  acao = 1; }   // vira à esquerda
  else if (curvaAtual == 2) { mover(ext, inte);  acao = 2; }   // vira à direita
  else                      { mover(reto, reto); acao = 0; }

  if (MOSTRAR_SENSORES && acao != ultimaAcao) {
    ultimaAcao = acao;
    const char* nomes[] = { "LINHA: reto", "LINHA: virando a ESQUERDA", "LINHA: virando a DIREITA" };
    Serial.println(nomes[acao]);
  }
  return false;
}

// Obstáculo "de verdade": com o palete no garfo, leituras muito perto são o próprio palete
bool obstaculoReal(bool comCarga) {
  if (!obstaculoPerto) return false;
  if (comCarga && distanciaM > 0 && distanciaM < DIST_CARGA_PROPRIA_M) return false;
  return true;
}

void esperarLiberar(Etapa voltarPara, bool comCarga) {
  parar();
  etapaAposObstaculo = voltarPara;
  ignorarObstaculo = comCarga;
  mudarEtapa(E_ESPERANDO_LIVRE, "obstaculo no caminho - aguardando liberar");
}

// ===================== ENCAIXE =====================
// A distância até o palete é medida ANTES de descer o garfo (E_MEDINDO_PALETE).
// Depois que o garfo desce ele fica na frente do ultrassom, então aqui o sensor
// NÃO é usado: ela só dá os pulsos calculados para andar a distância + EXTRA_ENCAIXE_CM.
ResultadoEncaixe encaixar() {
  int alvo = pulsosNecessarios;
  int limite = alvo + (SENSOR_ENCAIXE >= 0 ? PULSOS_EXTRA_MAX : 0);
  if (limite > MAX_PULSOS_ENCAIXE) limite = MAX_PULSOS_ENCAIXE;
  int pulsos = 0;

  enviar("AUTO: encaixando: " + String(alvo) + " pulsos de " + String(PULSO_LIGADO_MS) + " ms");

  while (pulsos < limite) {
    if (pedirParar || modo != MODO_AUTO) return ENC_CANCELADO;
    if (SENSOR_ENCAIXE >= 0 && digitalRead(SENSOR_ENCAIXE) == LOW) { pulsosEncaixe = pulsos; return ENC_OK_CHAVE; }
    if (SENSOR_ENCAIXE < 0 && pulsos >= alvo) break;

    // Um pulso
    mover(VEL_ENCAIXE, VEL_ENCAIXE);
    delay(PULSO_LIGADO_MS);
    parar();
    delay(PULSO_PARADO_MS);
    pulsos++;
    Serial.printf("ENCAIXE: pulso %d de %d\n", pulsos, alvo);
  }

  pulsosEncaixe = pulsos;
  if (SENSOR_ENCAIXE >= 0) {         // com chave: chegou aqui sem a chave fechar
    return (digitalRead(SENSOR_ENCAIXE) == LOW) ? ENC_OK_CHAVE : ENC_FALHA;
  }
  return ENC_OK_CALCULO;
}

// Máquina de etapas do modo autônomo (chamada a cada volta do loop)
void executarAuto() {
  static float refDist = 0;
  static unsigned long inicioParadoMs = 0;
  static int ultimoSegundo = -1;
  static float somaDist = 0;
  static int   nDist = 0;
  static bool giroViuLinha = false;
  static bool giroFinal = false;     // true = giro na origem (fim do ciclo)
  static int  marcas = 0;            // marcas contadas no trecho atual
  unsigned long t = millis() - inicioEtapaMs;

  switch (etapa) {

    // ---------- PREPARAÇÃO: GARFO NA ALTURA DE VIAGEM ----------
    case E_VIAGEM_INICIO:
      if (t < 300) break;              // espera leituras novas do ultrassom
      if (garfoNoSensor()) {
        mudarEtapa(E_VIAGEM_SUBINDO_SAIR, "garfo na frente do sensor - SUBINDO ate sair");
      } else {
        mudarEtapa(E_VIAGEM_DESCENDO_ACHAR, "DESCENDO ate o garfo ficar na frente do sensor");
      }
      break;

    case E_VIAGEM_DESCENDO_ACHAR: {
      // Desce até o garfo aparecer na frente do sensor (no máximo o curso todo)
      unsigned long descidaMax = (unsigned long)(CURSO_GARFO_MS / FATOR_DESCIDA) + FOLGA_FINAL_MS;
      if (garfoNoSensor()) {
        pararGarfo();
        mudarEtapa(E_VIAGEM_SUBINDO_SAIR, "garfo achado - SUBINDO ate sair da frente do sensor");
        break;
      }
      if (t >= descidaMax || naBase()) {   // chegou no chão e o sensor não viu: garfo abaixo do feixe
        pararGarfo();
        posGarfoMs = 0;
        inicioSubidaChaoMs = millis();     // vai medir quanto tempo leva do chão ao ponto de viagem
        moverGarfo(1);
        mudarEtapa(E_VIAGEM_SUBINDO_ACHAR, "garfo no chao - SUBINDO ate aparecer na frente do sensor");
        break;
      }
      moverGarfo(-1);
      break;
    }

    case E_VIAGEM_SUBINDO_ACHAR:
      if (garfoNoSensor()) {
        mudarEtapa(E_VIAGEM_SUBINDO_SAIR, "garfo achado - SUBINDO ate sair da frente do sensor");
        break;
      }
      if (t >= CURSO_GARFO_MS + FOLGA_FINAL_MS || noTopo()) {
        pararGarfo();
        pararAuto("o ultrassom nao enxerga o garfo - afaste o sensor do garfo ou mude a altura dele");
        break;
      }
      moverGarfo(1);
      break;

    case E_VIAGEM_SUBINDO_SAIR:
      if (saiuFeixeMs == 0 && sensorLivre()) saiuFeixeMs = millis();   // saiu do feixe

      if (saiuFeixeMs != 0 && millis() - saiuFeixeMs >= MARGEM_VIAGEM_MS) {
        pararGarfo();
        if (inicioSubidaChaoMs != 0) {     // a busca passou pelo chão: mediu a subida
          subirChaoViagemMs = millis() - inicioSubidaChaoMs;
          enviar("AUTO: medido: chao -> ponto de viagem = " + String(subirChaoViagemMs) + " ms");
        }
        inicioTrechoMs = millis();
        odoInicioTrechoCm = distanciaPercorridaCm;
        mudarEtapa(E_INDO_A, "ponto de viagem encontrado - indo para o ponto A (palete)");
        break;
      }
      if (t >= CURSO_GARFO_MS + FOLGA_FINAL_MS || noTopo()) {   // subiu tudo e continua vendo algo
        pararGarfo();
        pararAuto("tem algo na frente do ultrassom - deixe a frente livre e tente de novo");
        break;
      }
      moverGarfo(1);
      break;

    // ---------- ORIGEM -> PONTO A ----------
    case E_INDO_A: {
      // Zona de desaceleração: viu algo à frente -> anda mais devagar
      bool perto = distanciaM > 0 && distanciaM < DIST_DESACELERAR_M;
      if (perto && fatorLinhaPct == 100) enviar("AUTO: algo a frente - desacelerando");
      fatorLinhaPct = perto ? FATOR_LENTO_PCT : 100;

      if (obstaculoPerto) {            // possível palete: freia e para na frente
        frear();
        fatorLinhaPct = 100;
        enviar("AUTO: DISTANCIA origem -> palete: " +
               String((distanciaPercorridaCm - odoInicioTrechoCm) / 100.0, 2) + " m (estimada)");
        refDist = distanciaM;
        inicioParadoMs = millis();
        ultimoSegundo = -1;
        somaDist = 0; nDist = 0;
        mudarEtapa(E_CONFIRMANDO_PALETE, "obstaculo a " + String(distanciaM, 2) +
                   " m - confirmando se e o palete");
        break;
      }
      seguirLinhaPasso(false);         // passa reto pelas marcas até achar o palete
      break;
    }

    case E_CONFIRMANDO_PALETE: {
      parar();
      if (!obstaculoPerto) {
        mudarEtapa(E_INDO_A, "obstaculo saiu antes de " + String(TEMPO_CONFIRMA_PALETE_MS / 1000) +
                   " s - nao era o palete, seguindo a rota");
        break;
      }
      if (TOLERANCIA_PALETE_M > 0 && distanciaM > 0 && fabs(distanciaM - refDist) > TOLERANCIA_PALETE_M) {
        refDist = distanciaM;
        inicioParadoMs = millis();
        ultimoSegundo = -1;
        somaDist = 0; nDist = 0;
        enviar("AUTO: obstaculo se mexeu - recomecando a contagem");
      }
      if (distanciaM > 0) { somaDist += distanciaM; nDist++; }   // média = medida precisa
      unsigned long parado = millis() - inicioParadoMs;
      int seg = parado / 1000;
      if (seg != ultimoSegundo) {
        ultimoSegundo = seg;
        enviar("AUTO: obstaculo a frente... " + String(seg) + " de " +
               String(TEMPO_CONFIRMA_PALETE_MS / 1000) + " s");
      }
      if (parado >= TEMPO_CONFIRMA_PALETE_MS) {
        mudarEtapa(E_MEDINDO_PALETE, "PONTO A: palete confirmado - medindo a distancia");
      }
      break;
    }

    case E_MEDINDO_PALETE: {
      // Mede ANTES de descer o garfo (garfo fora da frente do sensor)
      parar();
      if (t < 400) break;              // empilhadeira bem parada
      float leit[9];
      int n = 0;
      for (int i = 0; i < 9; i++) {
        float d = lerUltrassom();
        if (d > 0) leit[n++] = d;
        delay(60);
      }
      if (n == 0) {                    // não conseguiu medir: usa a média da confirmação
        distPaleteM = nDist > 0 ? somaDist / nDist : refDist;
      } else {                         // mediana das leituras
        for (int i = 0; i < n - 1; i++)
          for (int j = i + 1; j < n; j++)
            if (leit[j] < leit[i]) { float x = leit[i]; leit[i] = leit[j]; leit[j] = x; }
        distPaleteM = leit[n / 2];
      }
      float avancoCm = distPaleteM * 100.0 + EXTRA_ENCAIXE_CM;
      pulsosNecessarios = (int)roundf(avancoCm / CM_POR_PULSO);   // com o pulso normal
      if (pulsosNecessarios < 1) pulsosNecessarios = 1;
      if (pulsosNecessarios > MAX_PULSOS_ENCAIXE) {
        enviar("AUTO: ATENCAO: precisaria de " + String(pulsosNecessarios) + " pulsos - limitado a " +
               String(MAX_PULSOS_ENCAIXE) + " (aumente PULSO_LIGADO_MS e recalibre)");
        pulsosNecessarios = MAX_PULSOS_ENCAIXE;
      }
      enviar("AUTO: PONTO A: palete a " + String(distPaleteM * 100.0, 1) + " cm -> avancar " +
             String(avancoCm, 1) + " cm (" + String(pulsosNecessarios) + " pulsos de " +
             String(PULSO_LIGADO_MS) + " ms)");
      garfoChegou = false;
      moverGarfo(-1);
      mudarEtapa(E_BAIXANDO_GARFO_A, "PONTO A: descendo o garfo");
      break;
    }

    case E_BAIXANDO_GARFO_A:
      // Desce do ponto de viagem até o chão (por tempo)
      if (!garfoChegou) {
        if (t >= TEMPO_DESCER_VIAGEM_CHAO_MS + EXTRA_DESCIDA_ENCAIXE_MS || naBase()) {
          pararGarfo();
          posGarfoMs = 0;
          garfoChegou = true;
          inicioEtapaMs = millis();
          enviar("AUTO: PONTO A: garfo no chao");
        } else {
          moverGarfo(-1);
        }
        break;
      }
      // Pequena pausa com o garfo parado e então começa o encaixe
      if (t >= PAUSA_ANTES_ENCAIXE_MS) {
        ignorarObstaculo = true;       // precisa avançar "contra" o palete
        mudarEtapa(E_ENCAIXANDO, "PONTO A: encaixando devagar");
      }
      break;

    case E_ENCAIXANDO: {
      ResultadoEncaixe r = encaixar();
      frear();
      if (r == ENC_OK_CALCULO || r == ENC_OK_CHAVE) {
        moverGarfo(1);                 // começa a subir com o palete
        mudarEtapa(E_LEVANTANDO_PALETE, String("PONTO A: encaixado ") +
                   (r == ENC_OK_CHAVE ? "pela chave" : "pela distancia") +
                   " (" + String(pulsosEncaixe) + " pulsos) - subindo para o modo viagem");
      } else if (r == ENC_FALHA) {
        pararAuto("NAO confirmou o encaixe do palete - verifique e use o manual");
      }
      // ENC_CANCELADO: o loop trata o PARAR
      break;
    }

    case E_LEVANTANDO_PALETE:
      if (t >= subirChaoViagemMs + (unsigned long)(EXTRA_DESCIDA_ENCAIXE_MS * FATOR_DESCIDA) +
               EXTRA_SUBIDA_COM_PALETE_MS || noTopo()) {   // até o ponto de viagem (com o palete)
        pararGarfo();
        ignorarObstaculo = true;       // obstáculos reais são tratados em E_LEVANDO_B
        inicioTrechoMs = millis();
        odoInicioTrechoCm = distanciaPercorridaCm;
        marcas = 0;
        mudarEtapa(E_LEVANDO_B, "palete carregado - levando para o ponto B");
      }
      break;

    // ---------- PONTO A -> PONTO B ----------
    case E_LEVANDO_B: {
      if (VERIFICAR_OBSTACULO_COM_CARGA && obstaculoReal(true)) {
        esperarLiberar(E_LEVANDO_B, true);
        break;
      }
      float andadoM = (distanciaPercorridaCm - odoInicioTrechoCm) / 100.0;
      if (andadoM > DIST_MAX_TRECHO_M) {
        frear();
        pararAuto("andou demais sem achar o ponto B - confira a marca e os sensores de linha");
        break;
      }
      bool chegouPelaDistancia = DIST_PALETE_ATE_B_M > 0 && andadoM >= DIST_PALETE_ATE_B_M;
      bool achouMarca = seguirLinhaPasso(true);
      if (achouMarca) marcas++;
      if (achouMarca || chegouPelaDistancia) {
        if (marcas >= MARCAS_ATE_B || chegouPelaDistancia) {
          frear();
          enviar("AUTO: DISTANCIA palete -> ponto B: " +
                 String((distanciaPercorridaCm - odoInicioTrechoCm) / 100.0, 2) + " m (estimada)");
          moverGarfo(-1);
          mudarEtapa(E_BAIXANDO_GARFO_B, "PONTO B: descarregando o palete");
        } else {
          enviar("AUTO: marca " + String(marcas) + " de " + String(MARCAS_ATE_B) +
                 " - seguindo para o ponto B");
        }
      }
      break;
    }

    case E_BAIXANDO_GARFO_B:
      if (t >= TEMPO_DESCER_VIAGEM_CHAO_MS +
               (unsigned long)(EXTRA_SUBIDA_COM_PALETE_MS / FATOR_DESCIDA) || naBase()) {   // desce o palete até o chão
        pararGarfo();
        posGarfoMs = 0;
        ignorarObstaculo = false;
        mudarEtapa(E_RECUANDO, "PONTO B: recuando para soltar o palete");
      }
      break;

    case E_RECUANDO:
      mover(-VEL_RECUO, -VEL_RECUO);
      if (t >= TEMPO_RECUO_MS) {
        parar();
        moverGarfo(1);
        mudarEtapa(E_SUBINDO_GARFO_VIAGEM, "PONTO B: garfo para o ponto de viagem");
      }
      break;

    case E_SUBINDO_GARFO_VIAGEM:
      if (t >= subirChaoViagemMs || noTopo()) {   // volta ao ponto de viagem
        pararGarfo();
        giroViuLinha = false;
        giroFinal = false;
        mudarEtapa(E_GIRANDO, "PONTO B: girando 180 graus");
      }
      break;

    case E_GIRANDO:
      if (GIRO_PARA_DIREITA) mover(VEL_GIRO, -VEL_GIRO);
      else                   mover(-VEL_GIRO, VEL_GIRO);

      if (t >= TEMPO_GIRO_MIN_MS) {
        // Um sensor passa pelo preto e, quando os dois voltam ao claro,
        // a faixa está entre eles (alinhado)
        if (!giroViuLinha) {
          if (linhaEsq || linhaDir) giroViuLinha = true;
        } else if (!linhaEsq && !linhaDir) {
          frear();                     // freia na hora para não passar da linha
          ignorarObstaculo = false;
          if (giroFinal) {
            pararAuto("na ORIGEM, virada para a pista - ciclo concluido");
          } else {
            inicioTrechoMs = millis();
            odoInicioTrechoCm = distanciaPercorridaCm;
            marcas = 0;
            mudarEtapa(E_VOLTANDO_ORIGEM, "linha encontrada - voltando para a origem");
          }
          break;
        }
      }
      if (t >= TEMPO_GIRO_MAX_MS) pararAuto("nao encontrou a linha no giro de 180 graus");
      break;

    // ---------- PONTO B -> ORIGEM ----------
    case E_VOLTANDO_ORIGEM: {
      if (obstaculoPerto) {
        esperarLiberar(E_VOLTANDO_ORIGEM, false);
        break;
      }
      float andadoM = (distanciaPercorridaCm - odoInicioTrechoCm) / 100.0;
      if (andadoM > DIST_MAX_TRECHO_M) {
        frear();
        pararAuto("andou demais sem achar a origem - confira a marca e os sensores de linha");
        break;
      }
      bool chegouPelaDistancia = DIST_B_ATE_ORIGEM_M > 0 && andadoM >= DIST_B_ATE_ORIGEM_M;
      bool achouMarca = seguirLinhaPasso(true);
      if (achouMarca) {
        marcas++;
        if (marcas < MARCAS_ATE_ORIGEM && !chegouPelaDistancia) {
          enviar("AUTO: marca " + String(marcas) + " de " + String(MARCAS_ATE_ORIGEM) +
                 " - seguindo para a origem");
          break;
        }
      }
      if (achouMarca || chegouPelaDistancia) {
        frear();
        enviar("AUTO: DISTANCIA ponto B -> origem: " + String(andadoM, 2) + " m (estimada)");
        if (GIRAR_NA_ORIGEM) {
          giroViuLinha = false;
          giroFinal = true;
          mudarEtapa(E_GIRANDO, "ORIGEM: girando 180 graus para o proximo ciclo");
        } else {
          pararAuto("chegou na ORIGEM - ciclo concluido");
        }
      }
      break;
    }

    // ---------- OBSTÁCULO NO CAMINHO ----------
    case E_ESPERANDO_LIVRE: {
      parar();
      bool comCarga = (etapaAposObstaculo == E_LEVANDO_B);
      bool livre = comCarga ? !obstaculoReal(true) : !obstaculoPerto;
      if (livre) {
        ignorarObstaculo = comCarga;
        etapa = etapaAposObstaculo;    // volta para o trecho, sem reiniciar o trecho
        inicioEtapaMs = millis();
        enviar("AUTO: caminho livre - continuando");
      }
      break;
    }
  }
}

// ===================== JOYSTICK DO APP =====================
int paraPWM(int pct) {
  if (pct == 0) return 0;
  int pwm = map(abs(pct), 1, 100, min(PWM_MINIMO, velocidade), velocidade);
  return pct > 0 ? pwm : -pwm;
}

void moverJoystick(int x, int y) {
  x = constrain(x, -100, 100);
  y = constrain(y, -100, 100);
  if (abs(x) < ZONA_MORTA) x = 0;
  if (abs(y) < ZONA_MORTA) y = 0;
  x = x * VEL_CURVA / 100;

  int esq = y + x;
  int dir = y - x;
  int maior = max(abs(esq), abs(dir));
  if (maior > 100) { esq = esq * 100 / maior; dir = dir * 100 / maior; }

  mover(paraPWM(esq), paraPWM(dir));
}

bool tratarJoystick(const String& cmd) {
  int x, y, e = 0;
  int lidos = sscanf(cmd.c_str(), " %d , %d , %d", &x, &y, &e);
  if (lidos < 2) return false;

  pedirTeste = false;
  modoJoystick = true;
  ultimoJoystickMs = millis();

  if (lidos < 3) e = 0;
  if (JOYSTICK_INVERTE_X) x = -x;
  if (JOYSTICK_INVERTE_Y) y = -y;

  // No autônomo, o app parado é ignorado (inclusive o garfo, que está sob controle
  // da missão). Mexeu no joystick ou no slider = volta para o MANUAL.
  if (modo == MODO_AUTO) {
    if (abs(x) >= ZONA_MORTA || abs(y) >= ZONA_MORTA || abs(e) >= ZONA_MORTA_GARFO) {
      pararAuto("controle assumido pelo app");
    } else {
      return true;
    }
  }

  moverJoystick(x, y);
  garfoApp(constrain(e, -100, 100));
  return true;
}

// ===================== TESTE AUTOMÁTICO DAS RODAS =====================
bool esperar(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (!conectado || !pedirTeste || pedirParar) { parar(); return false; }
    delay(10);
  }
  return true;
}

void testeRodas() {
  sairDoAutomatico();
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
  parar();
  pedirTeste = false;
  enviar("TESTE: fim");
}

// ===================== CALIBRAÇÃO DO RPM =====================
// "P180": anda reto 3 s com PWM 180 -> meça com trena -> "M45" (cm andados)
void calibrarAndar(int pwm) {
  sairDoAutomatico();
  pwm = constrain(pwm, 0, 255);
  ultimoPwmCal = pwm;
  pararGarfo();
  enviar("CAL: andando com PWM " + String(pwm) + " por " + String(CAL_TEMPO_MS / 1000) + " s");
  mover(pwm, pwm);
  unsigned long t0 = millis();
  while (millis() - t0 < CAL_TEMPO_MS) {
    if (pedirParar) break;
    delay(10);
  }
  parar();
  enviar("CAL: meca a distancia e envie M<cm>. Ex.: M45");
}

void calibrarMedida(float cm) {
  if (ultimoPwmCal == 0 || cm <= 0) { enviar("CAL: rode primeiro P<pwm>"); return; }
  float rpm = cm / (PI * DIAMETRO_RODA_CM) / (CAL_TEMPO_MS / 1000.0) * 60.0;
  enviar("CAL: PWM " + String(ultimoPwmCal) + " = " + String(rpm, 0) + " RPM");
}

// ===================== CALIBRAÇÃO DOS PULSOS DE ENCAIXE =====================
// "K20": dá 20 pulsos de encaixe -> meça os cm andados -> "J7.5"
int ultimosPulsosCal = 0;

void calibrarPulsos(int n) {
  sairDoAutomatico();
  n = constrain(n, 1, 200);
  ultimosPulsosCal = n;
  enviar("CAL: dando " + String(n) + " pulsos de encaixe...");
  ignorarObstaculo = true;           // normalmente se calibra na frente do palete
  for (int i = 0; i < n && !pedirParar; i++) {
    mover(VEL_ENCAIXE, VEL_ENCAIXE);
    delay(PULSO_LIGADO_MS);
    parar();
    delay(PULSO_PARADO_MS);
  }
  ignorarObstaculo = false;
  enviar("CAL: meca quantos cm andou e envie J<cm>. Ex.: J7.5");
}

void calibrarPulsosMedida(float cm) {
  if (ultimosPulsosCal == 0 || cm <= 0) { enviar("CAL: rode primeiro K<pulsos>"); return; }
  enviar("CAL: CM_POR_PULSO = " + String(cm / ultimosPulsosCal, 3) +
         "  (coloque esse valor no codigo)");
}

// ===================== COMANDOS =====================
void ajustarVelocidade(int delta) {
  velocidade = constrain(velocidade + delta, 60, 255);
  enviar("Velocidade: " + String(velocidade * 100 / 255) + "%");
}

void tratarBotao(char botao, bool pressionado) {
  modoJoystick = false;
  if (!pressionado) {
    if (botao >= '5' && botao <= '8' && modo == MODO_MANUAL) parar();
    return;
  }
  switch (botao) {
    case '5': sairDoAutomatico(); pedirTeste = false; frente();   break;
    case '6': sairDoAutomatico(); pedirTeste = false; tras();     break;
    case '7': sairDoAutomatico(); pedirTeste = false; esquerda(); break;
    case '8': sairDoAutomatico(); pedirTeste = false; direita();  break;
    case '1': pedirTeste = true;                                  break;
    case '2': iniciarAuto();                                      break;
    case '3': pararAuto("botao 3");                               break;
    case '4': pedirTeste = false; pararTudo(); enviar("PARADO");  break;
  }
}

void tratarTexto(String cmd) {
  modoJoystick = false;
  cmd.toUpperCase();
  for (unsigned int i = 0; i < cmd.length(); i++) {
    char c = cmd[i];
    switch (c) {
      case 'F':           sairDoAutomatico(); pedirTeste = false; frente();   enviar("Frente");   break;
      case 'T': case 'B': sairDoAutomatico(); pedirTeste = false; tras();     enviar("Tras");     break;
      case 'E': case 'L': sairDoAutomatico(); pedirTeste = false; esquerda(); enviar("Esquerda"); break;
      case 'D': case 'R': sairDoAutomatico(); pedirTeste = false; direita();  enviar("Direita");  break;
      case 'S': pedirTeste = false; pararTudo(); enviar("Parado"); break;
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

void processarComando(const String& original) {
  String cmd = original;
  cmd.trim();
  String up = cmd;
  up.toUpperCase();

  // Palavras inteiras (vindas do Serial; pelo BLE já chegam como flags)
  if (up == "AUTO" || up == "LINHA") { iniciarAuto(); return; }
  if (up == "MANUAL") { pararAuto("comando MANUAL"); return; }
  if (up == "PARAR")  { pedirTeste = false; pararTudo(); enviar("PARADO"); return; }
  if (up == "BASE")   { garfoParaBase(); return; }
  if (up == "Z")      { distanciaPercorridaCm = 0; enviar("Distancia zerada"); return; }
  if (up == "GZ")     { posGarfoMs = 0; enviar("Garfo marcado como EMBAIXO (0%)"); return; }
  if (up == "GT")     { posGarfoMs = CURSO_GARFO_MS; enviar("Garfo marcado como EM CIMA (100%)"); return; }
  if (up == "GP")     { enviar("Garfo em " + String(garfoPct()) + "% (estimado)"); return; }

  // Calibração: P<pwm> / M<cm>
  if (up.length() > 1 && isDigit(up[1])) {
    if (up[0] == 'P') { calibrarAndar(up.substring(1).toInt());    return; }
    if (up[0] == 'M') { calibrarMedida(up.substring(1).toFloat()); return; }
    if (up[0] == 'K') { calibrarPulsos(up.substring(1).toInt());       return; }
    if (up[0] == 'J') { calibrarPulsosMedida(up.substring(1).toFloat()); return; }
    if (up[0] == 'Q') {               // Q700 = gira 700 ms para a esquerda (calibrar 90°)
      sairDoAutomatico();
      unsigned long ms = constrain(up.substring(1).toInt(), 50, 5000);
      enviar("CAL: girando " + String(ms) + " ms para a esquerda (VEL_GIRO_90)");
      mover(-VEL_GIRO_90, VEL_GIRO_90);
      delay(ms);
      frear();
      enviar("CAL: girou 90 graus? Se faltou, aumente; se passou, diminua. Use em TEMPO_GIRO_90_MS");
      return;
    }
  }

  // Bluefruit Control Pad
  int pos = cmd.indexOf("!B");
  if (pos >= 0 && cmd.length() >= (unsigned)pos + 4) {
    tratarBotao(cmd[pos + 2], cmd[pos + 3] == '1');
    return;
  }

  // Joystick do app "x,y,garfo"
  if (cmd.indexOf(',') >= 0 && tratarJoystick(cmd)) return;

  tratarTexto(cmd);
}

// ===================== CALLBACKS BLE =====================
class ServidorCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override    { conectado = true; }
  void onDisconnect(BLEServer*) override { conectado = false; pedirTeste = false; }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    String v = String(c->getValue().c_str());
    v.trim();
    if (v.length() == 0) return;

    String up = v;
    up.toUpperCase();
    if (up == "BASE")   { pedirBase   = true; return; }
    if (up == "PARAR")  { pedirParar  = true; return; }
    if (up == "AUTO" || up == "LINHA") { pedirLinha = true; return; }
    if (up == "MANUAL") { pedirManual = true; return; }

    portENTER_CRITICAL(&travaComando);
    strlcpy(comandoBuf, v.c_str(), sizeof(comandoBuf));
    temComando = true;
    portEXIT_CRITICAL(&travaComando);
  }
};

// ===================== ENVIO PARA A API (tarefa separada) =====================
#if USAR_API
void tarefaApi(void*) {
  WiFiClientSecure cliente;
  cliente.setInsecure();
  HTTPClient http;
  unsigned long ultimoEnvio = 0;

  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("API: conectando ao Wi-Fi...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_SENHA);
      for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) vTaskDelay(pdMS_TO_TICKS(250));
      if (WiFi.status() != WL_CONNECTED) {
        Serial.println("API: Wi-Fi nao conectou, tentando em 5 s");
        vTaskDelay(pdMS_TO_TICKS(5000));
        continue;
      }
      Serial.print("API: Wi-Fi conectado, IP ");
      Serial.println(WiFi.localIP());
    }

    if (millis() - ultimoEnvio < INTERVALO_API_MS) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
    ultimoEnvio = millis();

    float rpm = (fabs(rpmEsq) + fabs(rpmDir)) / 2.0;
    char corpo[256];
    snprintf(corpo, sizeof(corpo),
             "{\"empilhadeira\":%d,"
             "\"posicao_x\":0,"
             "\"posicao_y\":0,"
             "\"nivel_bateria\":0,"
             "\"velocidade\":\"%.2f\","
             "\"peso_carga\":\"0\","
             "\"temperatura\":\"0\","
             "\"sensor_linha\":\"%d%d\","
             "\"obstaculo\":%d}",
             EMPILHADEIRA_ID, rpm, (int)linhaEsq, (int)linhaDir, (int)obstaculoPerto);

    if (http.begin(cliente, API_URL)) {
      http.addHeader("Content-Type", "application/json");
      http.setTimeout(30000);
      int codigo = http.POST((uint8_t*)corpo, strlen(corpo));
      if (codigo >= 200 && codigo < 300) Serial.printf("API: OK (%d)\n", codigo);
      else if (codigo < 0) Serial.printf("API: falha: %s\n", http.errorToString(codigo).c_str());
      else Serial.printf("API: erro %d: %s\n", codigo, http.getString().c_str());
      http.end();
    }
  }
}
#endif

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);

  // Rodas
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

  // Garfo
  pinMode(GARFO_IN1, OUTPUT); pinMode(GARFO_IN2, OUTPUT);
  if (GARFO_ENA >= 0) { pinMode(GARFO_ENA, OUTPUT); digitalWrite(GARFO_ENA, HIGH); }
  if (FIM_TOPO >= 0) pinMode(FIM_TOPO, INPUT_PULLUP);
  if (FIM_BASE >= 0) pinMode(FIM_BASE, INPUT_PULLUP);
  if (SENSOR_ENCAIXE >= 0) pinMode(SENSOR_ENCAIXE, INPUT_PULLUP);
  acionarGarfo(0);

  // Sensores
  pinMode(SENSOR_ESQ, INPUT);
  pinMode(SENSOR_DIR, INPUT);
  pinMode(TRIG, OUTPUT);
  digitalWrite(TRIG, LOW);
  pinMode(ECHO, INPUT);

  // Bluetooth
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

  // Wi-Fi + API (só se USAR_API = 1 e a rede foi configurada)
#if USAR_API
  if (strcmp(WIFI_SSID, "NOME_DA_REDE") != 0) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_SENHA);
    xTaskCreate(tarefaApi, "api", 10240, NULL, 1, NULL);
  } else {
    Serial.println("API: Wi-Fi nao configurado (WIFI_SSID) - telemetria para a API desligada");
  }
#else
  Serial.println("API desativada (USAR_API = 0)");
#endif

  Serial.println("Pronto! Conecte o app em \"" NOME_BLE "\".");
  Serial.println("Modo AUTONOMO: envie AUTO (app, Serial ou Bluefruit) ou botao 2 do Bluefruit.");

  if (AUTO_AO_LIGAR) {
    Serial.printf("Modo autonomo comeca em %lu s...\n", ESPERA_INICIO_MS / 1000);
    delay(ESPERA_INICIO_MS);
    iniciarAuto();
  }
}

// ===================== LOOP =====================
void loop() {
  // Conectou
  if (conectado && !estavaConectado) {
    estavaConectado = true;
    delay(300);
    enviar(modo == MODO_AUTO ? "Conectado! Modo AUTONOMO em andamento"
                             : "Conectado! Modo MANUAL (envie AUTO para o autonomo)");
  }

  // Desconectou
  if (!conectado && estavaConectado) {
    estavaConectado = false;
    modoJoystick = false;
    pedirBase = false;
    if (modo == MODO_MANUAL) pararTudo();
    else if (PARAR_AUTO_AO_DESCONECTAR) pararAuto("celular desconectado");
    Serial.println("Desconectado");
    delay(300);
    BLEDevice::startAdvertising();
  }

  // Comandos de palavra (BLE)
  if (pedirParar)  { pedirParar = false; pedirBase = false; pedirTeste = false; pararTudo(); enviar("PARADO"); }
  if (pedirBase)   { pedirBase = false; ultimoJoystickMs = millis(); garfoParaBase(); }
  if (pedirLinha)  { pedirLinha = false; iniciarAuto(); }
  if (pedirManual) { pedirManual = false; pararAuto("comando MANUAL"); }

  // Comando recebido pelo BLE
  if (temComando) {
    char buf[sizeof(comandoBuf)];
    portENTER_CRITICAL(&travaComando);
    strlcpy(buf, comandoBuf, sizeof(buf));
    temComando = false;
    portEXIT_CRITICAL(&travaComando);
    processarComando(String(buf));
  }

  // Comando pelo Serial Monitor
  if (Serial.available()) {
    String linha = Serial.readStringUntil('\n');
    linha.trim();
    if (linha.length() > 0) processarComando(linha);
  }

  // Teste automático das rodas
  if (pedirTeste) testeRodas();

  // Sensores (linha + ultrassom)
  atualizarSensores();

  // Modo autônomo
  if (modo == MODO_AUTO) executarAuto();

  // Obstáculo (só no AUTÔNOMO): corta o movimento para a frente que já estava acontecendo
  if (modo == MODO_AUTO && obstaculoPerto && !ignorarObstaculo && pwmEsqAtual + pwmDirAtual > 0) frear();

  // Garfo: posição estimada + fins de curso / tempo máximo
  atualizarPosGarfo();
  vigiarGarfo();

  // Failsafe do app: sem pacote por 500 ms
  if (modoJoystick && millis() - ultimoJoystickMs > FAILSAFE_JOYSTICK_MS) {
    modoJoystick = false;
    if (modo == MODO_MANUAL) {         // no autônomo a missão continua
      pararTudo();
      Serial.println("App sem sinal - motores parados");
    }
  }

  // Velocidade estimada + telemetria BLE
  atualizarVelocidade();
  enviarTelemetriaBLE();

  delay(1);
}