/*
 * Aula 3 - Menu com rolagem (versão com tela)
 *
 * O que faz: um menu com 6 opções. A tela (fonte média) só tem 4 linhas,
 * então o menu mostra 4 opções por vez e "rola" quando a seta passa da
 * primeira ou da última linha visível.
 *   Botão 1: sobe (opção anterior)
 *   Botão 2: desce (próxima opção)
 *   Botão 3: executa a opção
 *   Botão 4: ajuda
 * Opções: Dado (sorteia de 1 a 6), Tempo (há quanto tempo o Paçoca está
 * ligado), Contagem (regressiva de 5 a 1), Sobre, Moeda (cara ou coroa) e
 * Luzes (os LEDs do teclado acendem em sequência).
 * Depois de executar, aperte qualquer botão para voltar ao menu.
 *
 * Ligações: tela na porta I2C-5 e teclado na porta I2C-3.
 * Versão falada: aula3_menu_voz.ino (a fala não precisa de rolagem).
 *
 * ---------------------------------------------------------------------
 * COMO FUNCIONA A ROLAGEM
 *
 * Pense na tela como uma janela de 4 linhas que anda por cima da lista
 * de 6 opções. Duas variáveis controlam tudo:
 *   opcao = qual opção está escolhida (0 a 5)
 *   topo  = qual opção aparece na primeira linha da tela (0, 1 ou 2)
 *
 * Exemplo com topo = 1 e opcao = 3:
 *
 *     lista            tela
 *     0 Dado
 *     1 Tempo     ->   linha 0:  Tempo
 *     2 Contagem  ->   linha 1:  Contagem
 *     3 Sobre     ->   linha 2: >Sobre        (seta: linha = opcao - topo)
 *     4 Moeda     ->   linha 3:  Moeda
 *     5 Luzes
 *
 * A opção que vai em cada linha da tela é topo + linha.
 * A seta fica na linha opcao - topo.
 *
 * Quando a opção muda, a janela só anda se a opção sair dela:
 *   - se opcao < topo, a opção ficou acima da janela: topo = opcao
 *     (ela passa a ser a primeira linha);
 *   - se opcao > topo + 3, ficou abaixo: topo = opcao - 3
 *     (ela passa a ser a última linha).
 * Se a janela não andou, basta trocar a seta de lugar (rápido). Se andou,
 * as 4 linhas são reescritas.
 *
 * Na última coluna aparecem ^ (tem opção escondida acima) e v (tem opção
 * escondida abaixo), como a barra de rolagem de um celular.
 * ---------------------------------------------------------------------
 */
#define SUPORTE_DISPLAY_SSD1306 1
#define SUPORTE_TECLADO 1
#include "brickSimples.h"

SSD1306 tela = SSD1306(PORTA_I2C_5);
Teclado teclado = Teclado(PORTA_I2C_3);

const int TOTAL_OPCOES = 6;
const int LINHAS_TELA = 4;            /* fonte média: 4 linhas de 10 colunas */
const char *nomes[TOTAL_OPCOES] = {"Dado", "Tempo", "Contagem", "Sobre", "Moeda", "Luzes"};
int opcao = 0;                        /* opção escolhida (0 a 5) */
int topo = 0;                         /* opção que aparece na linha 0 da tela */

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

/* Fica esperando até algum dos 4 botões ser apertado. Devolve qual foi. */
int esperaBotao() {
    while (true) {
        brick.atualiza();
        for (int b = 1; b <= 4; b++) {
            if (apertou(b)) return b;
        }
    }
}

/* Escreve as 4 linhas da janela: seta, nome e indicador de rolagem.
 * Cada linha é escrita inteira (10 colunas), então o que estava antes
 * nela é apagado sem precisar limpar a tela. */
void desenhaLista() {
    for (int linha = 0; linha < LINHAS_TELA; linha++) {
        int i = topo + linha;                 /* opção que vai nesta linha */
        tela.setCursor(0, linha);
        if (i == opcao) tela.print(">");      /* coluna 0: seta */
        else tela.print(" ");
        tela.print(nomes[i]);                 /* colunas 1 a 8: nome */
        for (int c = strlen(nomes[i]); c < 8; c++) {
            tela.print(" ");                  /* completa o nome até 8 letras */
        }
        /* coluna 9: indicador de rolagem */
        if (linha == 0 && topo > 0) tela.print("^");
        else if (linha == LINHAS_TELA - 1 && topo + LINHAS_TELA < TOTAL_OPCOES) tela.print("v");
        else tela.print(" ");
    }
}

/* Volta para o menu depois de executar uma opção (ou da ajuda). */
void desenhaMenu() {
    tela.setFonte(SSD1306::FONTE_MEDIA);      /* também apaga a tela */
    desenhaLista();
}

/* Chamada depois que opcao mudou. Decide se a janela anda ou se só a
 * seta troca de linha. anterior é a opção de antes da mudança. */
void atualizaMenu(int anterior) {
    int topoAntes = topo;
    if (opcao < topo) topo = opcao;                               /* saiu por cima */
    if (opcao > topo + LINHAS_TELA - 1) topo = opcao - (LINHAS_TELA - 1);  /* saiu por baixo */

    if (topo != topoAntes) {
        desenhaLista();                       /* a janela andou: reescreve tudo */
    } else {
        tela.setCursor(0, anterior - topo);   /* só troca a seta de linha */
        tela.print(" ");
        tela.setCursor(0, opcao - topo);
        tela.print(">");
    }
}

void opcaoDado() {
    int numero = random(1, 7);                /* de 1 a 6 (o 7 não entra) */
    tela.setFonte(SSD1306::FONTE_GRANDE);     /* 5 colunas, 2 linhas */
    tela.setCursor(0, 0);
    tela.print("Saiu");
    tela.setCursor(2, 1);
    tela.print(numero);
    esperaBotao();
}

void opcaoTempo() {
    tela.setFonte(SSD1306::FONTE_MEDIA);
    tela.setCursor(0, 0);
    tela.print("Ligado ha");
    tela.setCursor(0, 3);
    tela.print("Aperte");
    /* Atualiza o tempo na tela até alguém apertar um botão. */
    while (true) {
        brick.atualiza();
        tela.setCursor(0, 1);
        tela.print(millis() / 1000);
        tela.print(" s   ");
        for (int b = 1; b <= 4; b++) {
            if (apertou(b)) return;
        }
    }
}

void opcaoContagem() {
    tela.setFonte(SSD1306::FONTE_GRANDE);
    for (int n = 5; n >= 1; n--) {
        tela.setCursor(2, 0);
        tela.print(n);
        brick.espera(1000);
    }
    tela.setCursor(0, 0);
    tela.print(" JA! ");
    esperaBotao();
}

void opcaoSobre() {
    tela.setFonte(SSD1306::FONTE_PEQUENA);    /* 21 colunas, 8 linhas */
    tela.setCursor(0, 0);
    tela.print("Eu sou o Pacoca");
    tela.setCursor(0, 2);
    tela.print("Biblioteca");
    tela.setCursor(0, 3);
    tela.print("brickSimples");
    tela.setCursor(0, 7);
    tela.print("Aperte um botao");
    esperaBotao();
}

void opcaoMoeda() {
    tela.setFonte(SSD1306::FONTE_GRANDE);
    tela.setCursor(0, 0);
    tela.print("Deu");
    tela.setCursor(0, 1);
    if (random(0, 2) == 0) tela.print("Cara");   /* 0 ou 1, metade das vezes cada */
    else tela.print("Coroa");
    esperaBotao();
}

void opcaoLuzes() {
    tela.setFonte(SSD1306::FONTE_MEDIA);
    tela.setCursor(0, 0);
    tela.print("Luzes!");
    tela.setCursor(0, 3);
    tela.print("Aperte");
    /* Acende um LED de cada vez, 1-2-3-4-1-2..., até apertar um botão. */
    int led = 1;
    uint32_t ultimaTroca = millis();
    teclado.alteraLed(led, true);
    while (true) {
        brick.atualiza();
        if (millis() - ultimaTroca >= 150) {
            teclado.alteraLed(led, false);
            led = led + 1;
            if (led > 4) led = 1;
            teclado.alteraLed(led, true);
            ultimaTroca = millis();
        }
        bool algum = false;
        for (int b = 1; b <= 4; b++) {
            if (apertou(b)) algum = true;
        }
        if (algum) break;
    }
    teclado.alteraLed(led, false);
}

void ajuda() {
    tela.setFonte(SSD1306::FONTE_MEDIA);
    tela.setCursor(0, 0);
    tela.print("1 sobe");
    tela.setCursor(0, 1);
    tela.print("2 desce");
    tela.setCursor(0, 2);
    tela.print("3 executa");
    tela.setCursor(0, 3);
    tela.print("4 ajuda");
    esperaBotao();
}

void setup() {
    brick.inicializa();
    brick.adiciona(tela);
    brick.adiciona(teclado);
    desenhaMenu();
}

void loop() {
    brick.atualiza();

    if (apertou(1)) {                          /* sobe */
        int anterior = opcao;
        opcao = opcao - 1;
        if (opcao < 0) opcao = TOTAL_OPCOES - 1;     /* do primeiro vai para o último */
        atualizaMenu(anterior);
    }
    if (apertou(2)) {                          /* desce */
        int anterior = opcao;
        opcao = opcao + 1;
        if (opcao >= TOTAL_OPCOES) opcao = 0;        /* do último volta para o primeiro */
        atualizaMenu(anterior);
    }
    if (apertou(3)) {                          /* executa */
        randomSeed(micros());     /* o momento exato do toque deixa o sorteio imprevisível */
        if (opcao == 0) opcaoDado();
        if (opcao == 1) opcaoTempo();
        if (opcao == 2) opcaoContagem();
        if (opcao == 3) opcaoSobre();
        if (opcao == 4) opcaoMoeda();
        if (opcao == 5) opcaoLuzes();
        desenhaMenu();
    }
    if (apertou(4)) {
        ajuda();
        desenhaMenu();
    }
}

/*
 * Experimente:
 * 1. Desça até a opção Luzes e depois aperte "desce" de novo. Para onde vai
 *    a seta? E o topo? Confira com as regras de atualizaMenu().
 * 2. Acrescente uma 7ª opção (no vetor nomes, em TOTAL_OPCOES e no botão 3).
 *    O que mais precisa mudar para a rolagem funcionar? (Resposta: nada!
 *    Por quê?)
 * 3. Troque a fonte do menu para FONTE_PEQUENA (8 linhas): mude LINHAS_TELA
 *    para 8. O que acontece com a rolagem? (Lembre que agora cabem 21
 *    colunas por linha.)
 * 4. Tire o randomSeed. Ligue o Paçoca e jogue a moeda 5 vezes. Desligue,
 *    ligue e jogue de novo. O que você percebe?
 * 5. Desafio: faça a rolagem "de página": quando passar da última linha,
 *    a janela anda 4 opções de uma vez (topo = 0, 4, 8...).
 */
