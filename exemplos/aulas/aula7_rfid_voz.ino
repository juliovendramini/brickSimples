/*
 * Aula 7 - Portaria com RFID (versão com voz)
 *
 * O que faz: um controle de acesso. O Paçoca guarda uma lista de até 8
 * cartões. Quem está na lista ouve "Acesso liberado, cartão 2" e a
 * cancela abre (o servo vai a 90 graus e volta); quem não está ouve
 * "Acesso negado".
 *   Botão 1: remover - o próximo cartão aproximado sai da lista
 *   Botão 2: cadastrar - o próximo cartão aproximado entra na lista
 *   Botão 3: cancela o cadastro ou a remoção
 *   Botão 4: fala quantos cartões estão cadastrados ("Cartões cadastrados: três")
 * Nos modos cadastrar e remover, o LED do botão fica aceso. Se nenhum
 * cartão chegar em 10 segundos, volta sozinho para o modo normal.
 *
 * Ligações: leitor RFID na porta I2C-2, buzzer ou fone na porta S3,
 * teclado na I2C-3 e servo na S1 (o servo é opcional).
 * Versão com tela: aula7_rfid_tela.ino (mesma lógica).
 *
 * Ideias principais:
 * - Todo cartão RFID tem um número de série gravado de fábrica, o UID.
 *   Para o programa, o cartão é só esse número: rfid.uid32() devolve os
 *   4 primeiros bytes dele como um número de 32 bits (uint32_t).
 * - "Cadastrar" é guardar o número num vetor. "Reconhecer" é procurar o
 *   número no vetor, olhando uma posição de cada vez (busca linear).
 * - "Remover" é tirar um elemento do meio do vetor: quem está depois dele
 *   anda uma posição para a frente, para não ficar buraco.
 * - Lembrete da aula 5: enquanto o Paçoca fala, o servo fica sem pulso.
 *   Por isso a cancela abre primeiro e a fala vem depois.
 */
#define SUPORTE_VOZ 1
#define SUPORTE_VOZ_NUMEROS 1
#define SUPORTE_TECLADO 1
#define SUPORTE_SERVO 1
#define SUPORTE_RFID 1
#include "brickSimples.h"
#include "falasAulas.h"

Voz voz = Voz(PORTA_BUZZER_3);
Teclado teclado = Teclado(PORTA_I2C_3);
RFID rfid = RFID(PORTA_I2C_2);

const int MAXIMO = 8;               /* tamanho da lista */
uint32_t cadastrados[MAXIMO];       /* os UIDs dos cartões cadastrados */
int total = 0;                      /* quantos cartões a lista tem agora */

const int MODO_NORMAL = 0;          /* cartão aproximado = pedido de entrada */
const int MODO_CADASTRAR = 1;       /* cartão aproximado = entra na lista */
const int MODO_REMOVER = 2;         /* cartão aproximado = sai da lista */
int modo = MODO_NORMAL;
uint32_t inicioModo = 0;            /* quando entrou no modo (millis) */
const uint32_t TEMPO_MODO = 10000;  /* 10 s para aproximar o cartão */

/* Mesma função da aula 2: true só no momento em que o botão é apertado. */
uint8_t estadoAnterior[5] = {Teclado::LIBERADO, Teclado::LIBERADO, Teclado::LIBERADO,
                             Teclado::LIBERADO, Teclado::LIBERADO};
uint32_t tempoMudanca[5] = {0, 0, 0, 0, 0};

bool apertou(uint8_t botao) {
    uint8_t agora = teclado.leBotao(botao);
    if (agora == estadoAnterior[botao]) return false;
    if (millis() - tempoMudanca[botao] < 30) return false;
    estadoAnterior[botao] = agora;
    tempoMudanca[botao] = millis();
    return agora == Teclado::APERTADO;
}

/* Procura o UID na lista. Devolve a posição (0 a total-1) ou -1 se não achou.
 * É a busca linear: olha cada posição, do começo até o fim da parte usada. */
int procura(uint32_t uid) {
    for (int i = 0; i < total; i++) {
        if (cadastrados[i] == uid) return i;
    }
    return -1;
}

/* Tira da lista o cartão da posição pos: cada cartão depois dele anda uma
 * posição para a frente (o da pos+1 vai para pos, o da pos+2 para pos+1...). */
void removeDaLista(int pos) {
    for (int i = pos; i < total - 1; i++) {
        cadastrados[i] = cadastrados[i + 1];
    }
    total = total - 1;
}

/* Acende o LED do botão do modo: 1 = remover, 2 = cadastrar. */
void mostraModo() {
    teclado.alteraLed(1, modo == MODO_REMOVER);
    teclado.alteraLed(2, modo == MODO_CADASTRAR);
}

/* ---------- o que acontece com cada cartão ---------- */

void pedidoDeEntrada(int pos) {
    if (pos < 0) {
        voz.iniciaFala(FALA_ACESSO_NEGADO);
        return;
    }
    servos.moveServo(PORTA_SERVO_1, 90);   /* abre a cancela primeiro... */
    brick.espera(400);                     /* ...e dá tempo dela chegar */
    voz.iniciaFala(FALA_ACESSO_LIBERADO);  /* "Acesso liberado. */
    voz.enfileirar(FALA_CARTAO);           /*  Cartão */
    voz.enfileirarNumero(pos + 1);         /*  dois." */
    voz.aguarda();
    brick.espera(1500);
    servos.moveServo(PORTA_SERVO_1, 0);    /* fecha */
}

void cadastra(uint32_t uid, int pos) {
    if (pos >= 0) {
        voz.iniciaFala(FALA_JA_CADASTRADO);
    } else if (total == MAXIMO) {
        voz.iniciaFala(FALA_LISTA_CHEIA);
    } else {
        cadastrados[total] = uid;          /* guarda no fim da parte usada */
        total = total + 1;
        voz.iniciaFala(FALA_CADASTRADO);   /* "Cadastrado. */
        voz.enfileirar(FALA_CARTAO);       /*  Cartão */
        voz.enfileirarNumero(total);       /*  três." */
    }
}

void removeCartao(int pos) {
    if (pos < 0) {
        voz.iniciaFala(FALA_NAO_CADASTRADO);
    } else {
        removeDaLista(pos);
        voz.iniciaFala(FALA_REMOVIDO);
    }
}

void setup() {
    brick.inicializa();
    brick.adiciona(voz);
    brick.adiciona(teclado);
    brick.adiciona(rfid);
    servos.iniciaServo(PORTA_SERVO_1);
    servos.moveServo(PORTA_SERVO_1, 0);      /* cancela fechada */
    brick.espera(300);
    voz.falar(FALA_APROXIME_CARTAO);
}

void loop() {
    brick.atualiza();

    /* Botões */
    if (apertou(2)) {
        modo = MODO_CADASTRAR;
        inicioModo = millis();
        mostraModo();
        voz.iniciaFala(FALA_MODO_CADASTRAR);   /* "Aproxime o cartão para cadastrar." */
    }
    if (apertou(1)) {
        modo = MODO_REMOVER;
        inicioModo = millis();
        mostraModo();
        voz.iniciaFala(FALA_MODO_REMOVER);
    }
    if (apertou(3) && modo != MODO_NORMAL) {
        modo = MODO_NORMAL;
        mostraModo();
        voz.iniciaFala(FALA_CANCELADO);
    }
    if (apertou(4)) {
        voz.iniciaFala(FALA_CARTOES_CADASTRADOS); /* "Cartões cadastrados: */
        voz.enfileirarNumero(total);              /*  três." */
    }

    /* Ninguém aproximou cartão a tempo: volta para o modo normal. */
    if (modo != MODO_NORMAL && millis() - inicioModo > TEMPO_MODO) {
        modo = MODO_NORMAL;
        mostraModo();
        voz.iniciaFala(FALA_TEMPO_ESGOTADO);
    }

    /* cartaoNovo() é true uma vez quando um cartão chega: deixar o cartão
     * parado em cima do leitor não conta de novo (é a "borda" do cartão). */
    if (rfid.cartaoNovo()) {
        uint32_t uid = rfid.uid32();
        int pos = procura(uid);
        if (modo == MODO_NORMAL) {
            pedidoDeEntrada(pos);
        } else {
            if (modo == MODO_CADASTRAR) cadastra(uid, pos);
            if (modo == MODO_REMOVER) removeCartao(pos);
            modo = MODO_NORMAL;               /* um cartão por vez */
            mostraModo();
        }
    }
}

/*
 * Experimente:
 * 1. Aproxime o mesmo cartão e deixe ele parado em cima do leitor. Quantas
 *    vezes o Paçoca fala? Compare com o apertou() da aula 2.
 * 2. Cadastre 3 cartões, remova o primeiro e aproxime os outros dois. Qual
 *    número cada um tem agora? Por quê? (Releia removeDaLista().)
 * 3. Mude MAXIMO para 2 e tente cadastrar 3 cartões.
 * 4. Desligue e ligue o Paçoca. A lista continua lá? Por quê?
 * 5. Desafio: guardar a lista na EEPROM (memória que não apaga ao
 *    desligar). Dica: EEPROM.put(0, cadastrados) e EEPROM.put(40, total)
 *    para gravar, EEPROM.get para ler no setup. Cuidado: a biblioteca já
 *    usa a EEPROM a partir do endereço 100 (calibração do sensor de cor e
 *    do giroscópio); os endereços de 0 a 99 estão livres.
 * 6. Desafio: no botão 4, depois do total, falar o número de cada cartão
 *    da lista ("cartão um, cartão dois...").
 */
