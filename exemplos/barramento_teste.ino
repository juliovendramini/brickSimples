/*
 * Teste de bancada do barramento de um fio (servo e motor inteligentes) na porta S2.
 *
 * Ligações: o fio de sinal das placas no pino de sinal da S2; 5V e GND da S2 nas placas.
 * Na placa de motor, os pinos RX e TX do conector (J1 pinos 4 e 5) vão juntos no sinal.
 *
 * O que faz:
 *   1. procura as placas (IDs 1 a 253) e lista no monitor serial (115200);
 *   2. a cada meio segundo pergunta o estado de cada placa achada, sem mexer em nada,
 *      e mostra a posição do servo ou os pulsos do motor, o tempo de cada conversa e
 *      os contadores de erro;
 *   3. o botão do Paçoca refaz a procura.
 * Isso também mantém as placas acordadas (sem comando elas param em 5 s e reiniciam em 10 s).
 *
 * Como usar: copie para o brickSimples.ino (na pasta da biblioteca), compile e grave.
 */
#define SUPORTE_BARRAMENTO 1
#include "brickSimples.h"

const uint8_t MAXIMO_PLACAS = 16;
uint8_t ids[MAXIMO_PLACAS];
char tipos[MAXIMO_PLACAS];
uint8_t quantidade = 0;

void procura() {
    quantidade = 0;
    Serial.println(F("Procurando placas no barramento (S2)..."));
    for (uint16_t id = 1; id <= 253 && quantidade < MAXIMO_PLACAS; id++) {
        char tipo = barramento.identifica((uint8_t)id);
        if (tipo) {
            ids[quantidade] = (uint8_t)id;
            tipos[quantidade] = tipo;
            quantidade++;
            Serial.print(tipo == 'S' ? F("  servo") : F("  motor"));
            Serial.print(F(" no ID "));
            Serial.println(id);
        }
    }
    Serial.print(quantidade);
    Serial.println(F(" placa(s) encontrada(s)."));
}

void setup() {
    brick.inicializa();
    barramento.inicializa();
    /* "interrupcao" é o normal. "consulta" quer dizer que o vetor da USART1 não está no lugar
     * esperado da tabela (outra biblioteca mexeu nela): funciona, mas espera cada resposta. */
    Serial.print(F("Recepcao do barramento por "));
    Serial.println(barramento.recepcaoPorInterrupcao() ? F("interrupcao") : F("consulta"));
    procura();
}

void mostraServo(uint8_t id) {
    uint8_t cmd[6] = {id, 9, 0, 0, 0, 0};       /* "posição" 2304: só responde, não mexe */
    uint8_t resp[6];
    uint32_t t = micros();
    Barramento::Resultado r = barramento.transacao(cmd, resp, 6);
    t = micros() - t;
    Serial.print(F("servo ")); Serial.print(id); Serial.print(F(": "));
    if (r == Barramento::OK) {
        Serial.print(F("posicao ")); Serial.print(((uint16_t)resp[1] << 8) | resp[2]);
        Serial.print(F(" potencia ")); Serial.print(resp[3]);
    } else {
        Serial.print(Barramento::textoResultado(r));
    }
    Serial.print(F(" (")); Serial.print(t); Serial.println(F(" us)"));
}

void mostraMotor(uint8_t id) {
    uint8_t cmd[6] = {id, 9, 0, 0, 0, 0};       /* MODO_ATUALIZA */
    uint8_t resp[8];
    uint32_t t = micros();
    Barramento::Resultado r = barramento.transacao(cmd, resp, 8);
    t = micros() - t;
    Serial.print(F("motor ")); Serial.print(id); Serial.print(F(": "));
    if (r == Barramento::OK) {
        int32_t pulsos = ((int32_t)resp[3] << 24) | ((int32_t)resp[4] << 16) | ((int32_t)resp[5] << 8) | resp[6];
        Serial.print(F("modo ")); Serial.print(resp[1]);
        Serial.print(F(" estado ")); Serial.print(resp[2]);
        Serial.print(F(" pulsos ")); Serial.print(pulsos);
    } else {
        Serial.print(Barramento::textoResultado(r));
    }
    Serial.print(F(" (")); Serial.print(t); Serial.println(F(" us)"));
}

void loop() {
    brick.atualiza();

    if (brick.botaoApertado()) {
        while (brick.botaoApertado()) brick.atualiza();
        procura();
    }

    static uint32_t ultimo = 0;
    if (millis() - ultimo >= 500) {
        ultimo = millis();
        for (uint8_t i = 0; i < quantidade; i++) {
            if (tipos[i] == 'S') mostraServo(ids[i]);
            else mostraMotor(ids[i]);
        }
        Serial.print(F("enviados ")); Serial.print(barramento.enviados);
        Serial.print(F(" ok ")); Serial.print(barramento.respostasOk);
        Serial.print(F(" sem resposta ")); Serial.print(barramento.semResposta);
        Serial.print(F(" CRC ")); Serial.print(barramento.errosCrc);
        Serial.print(F(" quadro ")); Serial.println(barramento.errosQuadro);
    }
}
