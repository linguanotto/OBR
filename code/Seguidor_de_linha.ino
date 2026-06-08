#include <Wire.h>
#include "Adafruit_TCS34725.h"

// ======================================================
// ROBÔ SEGUIDOR DE LINHA - 4 SENSORES IR + L298N
// Arduino Uno + motores
// Sensor ultrassônico com desvio de obstáculo
// Sensor extra à direita e à esquerda para recuperação
// Sensor de cor TCS3472B / TCS34725
// Detecta VERDE ou VERMELHO, freia e depois continua
// SEM Serial.print
// ======================================================


// ---------------- SENSOR DE COR TCS3472B/TCS34725 -------
// Arduino Uno:
// SDA = A4
// SCL = A5

Adafruit_TCS34725 tcs = Adafruit_TCS34725(
  TCS34725_INTEGRATIONTIME_2_4MS,
  TCS34725_GAIN_60X
);

bool sensorCorOK = false;

unsigned long ultimoSensorCor = 0;
int intervaloSensorCor = 20;

String corAtual = "SEM_COR";

uint16_t r, g, b, c;

int contadorCorParada = 0;
int leiturasParaConfirmarCor = 1;
// --------------------------------------------------------


// ---------------- VELOCIDADES DO SEGUIDOR ----------------
int velReta = 65;
int velCurva = 100;

int tempoMinimoCurva = 100;
// ---------------------------------------------------------


// ---------------- VELOCIDADES DO DESVIO ------------------
int velDesvio = 100;
int velGiroDesvio = 180;
// ---------------------------------------------------------


// ---------------- TEMPOS INDIVIDUAIS DO DESVIO -----------

int tempoGiro1_Direita = 600;
int tempoAnda1_Lado = 1300;

int tempoGiro2_Esquerda = 500;
int tempoAnda2_Frente = 2500;

int tempoGiro3_Esquerda = 400;
int tempoProcuraLinha = 3500;

int tempoGiro4_Direita = 300;
// ---------------------------------------------------------


// ---------------- SENSORES DE LINHA ----------------------
int sensorEsq = 2;          // sensor principal esquerdo
int sensorDir = 3;          // sensor principal direito
int sensorExtraDir = 4;     // sensor extra mais à direita
int sensorExtraEsq = A0;    // sensor extra mais à esquerda
// ---------------------------------------------------------


// ---------------- ULTRASSÔNICO ---------------------------
int trigPin = 11;
int echoPin = 12;

int distanciaParada = 8;
unsigned long ultimoUltrassonico = 0;
int intervaloUltrassonico = 100;
int distanciaAtual = -1;
// ---------------------------------------------------------


// ---------------- MOTOR ESQUERDO -------------------------
int IN1 = 6;
int IN2 = 7;
int ENA = 5;
// ---------------------------------------------------------


// ---------------- MOTOR DIREITO --------------------------
int IN3 = 8;
int IN4 = 9;
int ENB = 10;
// ---------------------------------------------------------


bool desviando = false;


void setup() {
  pinMode(sensorEsq, INPUT);
  pinMode(sensorDir, INPUT);
  pinMode(sensorExtraDir, INPUT);
  pinMode(sensorExtraEsq, INPUT);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  sensorCorOK = tcs.begin();
}


void loop() {
  // ======================================================
  // LEITURA DO SENSOR DE COR
  // ======================================================
  if (sensorCorOK && millis() - ultimoSensorCor >= intervaloSensorCor) {
    corAtual = lerCor();
    ultimoSensorCor = millis();

    if (corAtual == "VERMELHO") {
      contadorCorParada++;

      if (contadorCorParada >= leiturasParaConfirmarCor) {
        frear();
        delay(60);

        parar();
        delay(60);

        contadorCorParada = 0;
        return;
      }
    } else {
      contadorCorParada = 0;
    }
  }


  // ======================================================
  // LEITURA DO ULTRASSÔNICO
  // ======================================================
  if (millis() - ultimoUltrassonico >= intervaloUltrassonico) {
    distanciaAtual = medirDistancia();
    ultimoUltrassonico = millis();
  }


  // ======================================================
  // DESVIO DE OBSTÁCULO
  // ======================================================
  if (distanciaAtual > 0 && distanciaAtual <= distanciaParada && desviando == false) {
    desviando = true;

    desviarObstaculo();

    desviando = false;
    distanciaAtual = -1;

    return;
  }

  seguirLinha();
}


// ======================================================
// SENSOR DE COR - SOMENTE VERDE E VERMELHO
// ======================================================

String lerCor() {
  tcs.getRawData(&r, &g, &b, &c);

  // Se estiver muito escuro ou sem leitura boa, ignora
  if (c < 150) {
    return "SEM_COR";
  }

  float soma = r + g + b;

  if (soma == 0) {
    return "SEM_COR";
  }

  float rn = r / soma;
  float gn = g / soma;
  float bn = b / soma;

  

  // Detecta VERMELHO de forma mais rígida
  if (rn > gn * 1.00 && rn > bn * 1.00) {
    return "VERMELHO";
  }

  return "SEM_COR";
}


// ======================================================
// SEGUIR LINHA
// ======================================================

void seguirLinha() {
  int esq = digitalRead(sensorEsq);
  int dir = digitalRead(sensorDir);
  int extraDir = digitalRead(sensorExtraDir);
  int extraEsq = digitalRead(sensorExtraEsq);

  // Normalmente:
  // LOW  = branco
  // HIGH = preto

  if (extraDir == HIGH) {
    recuperarDireitaAteSensorDireito();
  }

  else if (extraEsq == HIGH) {
    recuperarEsquerdaAteSensorEsquerdo();
  }

  else if (esq == LOW && dir == LOW) {
    frente();
  }

  else if (esq == LOW && dir == HIGH) {
    direita();
  }

  else if (esq == HIGH && dir == LOW) {
    esquerda();
  }

  else {
    parar();
  }
}


// ======================================================
// RECUPERAÇÃO COM SENSOR EXTRA DA DIREITA
// ======================================================

void recuperarDireitaAteSensorDireito() {
  unsigned long inicio = millis();
  int tempoMaximoRecuperacao = 800;

  while (millis() - inicio < tempoMaximoRecuperacao) {
    int dir = digitalRead(sensorDir);
    int esq = digitalRead(sensorEsq);

    if (dir == HIGH) {
      parar();
      delay(50);
      return;
    }

    if (esq == HIGH) {
      parar();
      delay(50);
      return;
    }

    analogWrite(ENA, 180);
    analogWrite(ENB, 180);

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  }

  parar();
  delay(50);
}


// ======================================================
// RECUPERAÇÃO COM SENSOR EXTRA DA ESQUERDA
// ======================================================

void recuperarEsquerdaAteSensorEsquerdo() {
  unsigned long inicio = millis();
  int tempoMaximoRecuperacao = 800;

  while (millis() - inicio < tempoMaximoRecuperacao) {
    int esq = digitalRead(sensorEsq);
    int dir = digitalRead(sensorDir);

    if (esq == HIGH) {
      parar();
      delay(50);
      return;
    }

    if (dir == HIGH) {
      parar();
      delay(50);
      return;
    }

    analogWrite(ENA, 180);
    analogWrite(ENB, 180);

    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }

  parar();
  delay(50);
}


// ======================================================
// DESVIO DE OBSTÁCULO
// ======================================================

void desviarObstaculo() {
  parar();
  delay(200);

  girarDireitaTempo(tempoGiro1_Direita);
  parar();
  delay(100);

  andarFrenteTempo(tempoAnda1_Lado);
  parar();
  delay(100);

  girarEsquerdaTempo(tempoGiro2_Esquerda);
  parar();
  delay(100);

  andarFrenteTempo(tempoAnda2_Frente);
  parar();
  delay(100);

  girarEsquerdaTempo(tempoGiro3_Esquerda);
  parar();
  delay(100);

  andarAteAcharLinha(tempoProcuraLinha);
  parar();
  delay(100);

  girarDireitaTempo(tempoGiro4_Direita);
  parar();
  delay(100);
}


// ======================================================
// ANDAR ATÉ ACHAR LINHA PRETA
// ======================================================

void andarAteAcharLinha(int tempoMaximo) {
  unsigned long inicio = millis();

  while (millis() - inicio < tempoMaximo) {
    int esq = digitalRead(sensorEsq);
    int dir = digitalRead(sensorDir);
    int extraDir = digitalRead(sensorExtraDir);
    int extraEsq = digitalRead(sensorExtraEsq);

    if (esq == HIGH || dir == HIGH || extraDir == HIGH || extraEsq == HIGH) {
      parar();
      delay(100);
      return;
    }

    analogWrite(ENA, velDesvio);
    analogWrite(ENB, velDesvio);

    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  }

  parar();
}


// ======================================================
// SENSOR ULTRASSÔNICO
// ======================================================

int medirDistancia() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duracao = pulseIn(echoPin, HIGH, 8000);

  if (duracao == 0) {
    return -1;
  }

  int distancia = duracao * 0.034 / 2;

  return distancia;
}


// ======================================================
// MOVIMENTOS NORMAIS DO SEGUIDOR DE LINHA
// ======================================================

void frente() {
  analogWrite(ENA, velReta);
  analogWrite(ENB, velReta);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}


void direita() {
  analogWrite(ENA, velCurva);
  analogWrite(ENB, velCurva);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  delay(tempoMinimoCurva);
}


void esquerda() {
  analogWrite(ENA, velCurva);
  analogWrite(ENB, velCurva);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  delay(tempoMinimoCurva);
}


void parar() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}


void frear() {
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, HIGH);
}


// ======================================================
// MOVIMENTOS POR TEMPO PARA O DESVIO
// ======================================================

void andarFrenteTempo(int tempo) {
  analogWrite(ENA, velDesvio);
  analogWrite(ENB, velDesvio);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  delay(tempo);
}


void girarDireitaTempo(int tempo) {
  analogWrite(ENA, velGiroDesvio);
  analogWrite(ENB, velGiroDesvio);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);

  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  delay(tempo);
}


void girarEsquerdaTempo(int tempo) {
  analogWrite(ENA, velGiroDesvio);
  analogWrite(ENB, velGiroDesvio);

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);

  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  delay(tempo);
}