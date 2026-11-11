/*
 * Aula 7 - Portaria com RFID (versão com tela)
 *
 * O que faz: um controle de acesso. O Paçoca guarda uma lista de até 8
 * cartões. Quem está na lista abre a cancela (o servo vai a 90 graus por
 * 3 segundos e volta); quem não está é barrado.
 *   Botão 1: remover - o próximo cartão aproximado sai da lista
 *   Botão 2: cadastrar - o próximo cartão aproximado entra na lista
 *   Botão 3: cancela o cadastro ou a remoção
 *   Botão 4: mostra a lista de cartões
 * Nos modos cadastrar e remover, o LED do botão fica aceso. Se nenhum
 * cartão chegar em 10 segundos, volta sozinho para o modo normal.
 *
 * Ligações: leitor RFID na porta I2C-2, tela na I2C-5, teclado na I2C-3 e
 * servo na S1 (o servo é opcional: sem ele, o resto funciona igual).
 * Versão falada: aula7_rfid_voz.ino (mesma lógica).
 *
 * Ideias principais:
 * - Todo cartão RFID tem um número de série gravado de fábrica, o UID.
 *   Para o programa, o cartão é só esse número: rfid.uid32() devolve os
 *   4 primeiros bytes dele como um número de 32 bits (uint32_t).
 * - "Cadastrar" é guardar o número num vetor. "Reconhecer" é procurar o
 *   número no vetor, olhando uma posição de cada vez (busca linear).
 * - "Remover" é tirar um elemento do meio do vetor: quem está depois dele
 *   anda uma posição para a frente, para não ficar buraco.
 * - A lista fica na RAM: desligou o Paçoca, ela some (veja o desafio).
 */
#define SUPORTE_DISPLAY_SSD1306 1
#define SUPORTE_TECLADO 1
#define SUPORTE_SERVO 1
#define SUPORTE_RFID 1
#include "brickSimples.h"

SSD1306 tela = SSD1306(PORTA_I2C_5);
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

/* Fica esperando até algum dos 4 botões ser apertado. */
void esperaBotao() {
    while (true) {
        brick.atualiza();
        for (int b = 1; b <= 4; b++) {
            if (apertou(b)) return;
        }
    }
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

/* ---------- tela (fonte pequena: 21 colunas, 8 linhas) ---------- */

void escreveLinha(int linha, const char *texto) {
    tela.limpaLinha(linha);           /* apaga a linha e volta para o começo dela */
    tela.print(texto);
}

void mostraTotal() {
    tela.limpaLinha(1);
    tela.print("Cartoes: ");
    tela.print(total);
    tela.print(" de ");
    tela.print(MAXIMO);
}

/* Mostra o modo na tela e acende o LED do botão do modo (1 ou 2). */
void mostraModo() {
    if (modo == MODO_NORMAL) escreveLinha(3, "Modo: normal");
    if (modo == MODO_CADASTRAR) escreveLinha(3, "Modo: CADASTRAR");
    if (modo == MODO_REMOVER) escreveLinha(3, "Modo: REMOVER");
    teclado.alteraLed(1, modo == MODO_REMOVER);
    teclado.alteraLed(2, modo == MODO_CADASTRAR);
}

void mostraUid(uint32_t uid) {
    tela.limpaLinha(5);
    tela.print("UID ");
    tela.print(uid);                  /* o UID é só um número */
}

void desenhaTela() {
    tela.setFonte(SSD1306::FONTE_PEQUENA);   /* também apaga a tela */
    escreveLinha(0, "Portaria RFID");
    mostraTotal();
    mostraModo();
    escreveLinha(4, "Aproxime o cartao");
    escreveLinha(7, "1- 2+ 3 sai 4 lista");
}

/* Botão 4: a lista inteira, um cartão por linha. */
void mostraLista() {
    tela.setFonte(SSD1306::FONTE_PEQUENA);
    if (total == 0) escreveLinha(0, "Lista vazia");
    for (int i = 0; i < total; i++) {
        tela.setCursor(0, i);
        tela.print(i + 1);
        tela.print(": ");
        tela.print(cadastrados[i]);
    }
    esperaBotao();
    desenhaTela();
}

/* ---------- o que acontece com cada cartão ---------- */

void pedidoDeEntrada(int pos) {
    if (pos < 0) {
        escreveLinha(4, "NEGADO");
        return;
    }
    tela.limpaLinha(4);
    tela.print("LIBERADO: cartao ");
    tela.print(pos + 1);
    servos.moveServo(PORTA_SERVO_1, 90);   /* abre a cancela */
    brick.espera(3000);
    servos.moveServo(PORTA_SERVO_1, 0);    /* fecha */
}

void cadastra(uint32_t uid, int pos) {
    if (pos >= 0) {
        escreveLinha(4, "Ja estava na lista");
    } else if (total == MAXIMO) {
        escreveLinha(4, "Lista cheia");
    } else {
        cadastrados[total] = uid;          /* guarda no fim da parte usada */
        total = total + 1;
        tela.limpaLinha(4);
        tela.print("Cadastrado: cartao ");
        tela.print(total);
    }
}

void removeCartao(int pos) {
    if (pos < 0) {
        escreveLinha(4, "Nao estava na lista");
    } else {
        removeDaLista(pos);
        escreveLinha(4, "Removido");
    }
}

void setup() {
    brick.inicializa();
    brick.adiciona(tela);
    brick.adiciona(teclado);
    brick.adiciona(rfid);
    servos.iniciaServo(PORTA_SERVO_1);
    servos.moveServo(PORTA_SERVO_1, 0);      /* cancela fechada */
    desenhaTela();
}

void loop() {
    brick.atualiza();

    /* Botões */
    if (apertou(2)) {
        modo = MODO_CADASTRAR;
        inicioModo = millis();
        mostraModo();
        escreveLinha(4, "Aproxime o cartao");
    }
    if (apertou(1)) {
        modo = MODO_REMOVER;
        inicioModo = millis();
        mostraModo();
        escreveLinha(4, "Aproxime o cartao");
    }
    if (apertou(3) && modo != MODO_NORMAL) {
        modo = MODO_NORMAL;
        mostraModo();
        escreveLinha(4, "Cancelado");
    }
    if (apertou(4)) {
        mostraLista();
    }

    /* Ninguém aproximou cartão a tempo: volta para o modo normal. */
    if (modo != MODO_NORMAL && millis() - inicioModo > TEMPO_MODO) {
        modo = MODO_NORMAL;
        mostraModo();
        escreveLinha(4, "Tempo esgotado");
    }

    /* cartaoNovo() é true uma vez quando um cartão chega: deixar o cartão
     * parado em cima do leitor não conta de novo (é a "borda" do cartão). */
    if (rfid.cartaoNovo()) {
        uint32_t uid = rfid.uid32();
        int pos = procura(uid);
        mostraUid(uid);
        if (modo == MODO_NORMAL) {
            pedidoDeEntrada(pos);
        } else {
            if (modo == MODO_CADASTRAR) cadastra(uid, pos);
            if (modo == MODO_REMOVER) removeCartao(pos);
            modo = MODO_NORMAL;               /* um cartão por vez */
            mostraModo();
            mostraTotal();
        }
    }
}

/*
 * Experimente:
 * 1. Aproxime o mesmo cartão e deixe ele parado em cima do leitor. Quantas
 *    vezes a cancela abre? Compare com o apertou() da aula 2.
 * 2. Cadastre 3 cartões, remova o primeiro e veja a lista (botão 4). Qual
 *    número cada um tem agora? Por quê? (Releia removeDaLista().)
 * 3. Mude MAXIMO para 2 e tente cadastrar 3 cartões.
 * 4. Desligue e ligue o Paçoca. A lista continua lá? Por quê?
 * 5. Desafio: guardar a lista na EEPROM (memória que não apaga ao
 *    desligar). Dica: EEPROM.put(0, cadastrados) e EEPROM.put(40, total)
 *    para gravar, EEPROM.get para ler no setup. Cuidado: a biblioteca já
 *    usa a EEPROM a partir do endereço 100 (calibração do sensor de cor e
 *    do giroscópio); os endereços de 0 a 99 estão livres.
 * 6. Desafio: um cartão "mestre". Só depois de aproximar o cartão mestre é
 *    que os botões 1 e 2 funcionam.
 */
