/*
 * barramento.h - Barramento de um fio das placas de servo e de motor inteligentes
 * (placaControleServo e placaControleMotor, ATtiny1616), na porta S2 do Paçoca.
 *
 * O fio é half-duplex a 250000 baud (8N1). As placas só ligam o TX para responder.
 * No Paçoca tudo passa pelo pino de sinal da S2 (PB4 = D12 = RXD1):
 *   1. envio: o PB4 vira saída e o comando sai por software, bit a bit, com as
 *      interrupções desligadas (64 ciclos por bit a 16 MHz; 6 bytes = ~245 us);
 *   2. o PB4 volta a entrada com pull-up e o receptor da USART1 é ligado;
 *   3. a resposta chega pela USART1 de hardware (UBRR1 = 3: 250000 baud exatos) e a
 *      interrupção de recepção guarda os bytes num buffer, em segundo plano.
 * Com o receptor ligado o PB4 é entrada à força (datasheet), por isso ele fica
 * desligado durante o envio: não dá para ler o próprio eco no mesmo pino.
 *
 * Vetor da USART1: o ATmega328PB tem 45 vetores e o da recepção da USART1 é o 28
 * (endereço 0x70). Compilando para ATmega328P (Blockly@rduino) a tabela só tem 26
 * (até 0x64) e o 0x70 cai no meio do programa. Por isso, nesse caso, este arquivo
 * acrescenta três entradas na seção .vectors, que o ligador põe logo depois da tabela
 * do 328P: 26 e 27 vão para __bad_interrupt e a 28 para a nossa interrupção. O
 * inicializa() confere na flash se o 0x70 aponta mesmo para ela; se não apontar (outra
 * biblioteca mexeu na tabela), a interrupção não é ligada e a recepção vira consulta.
 *
 * Protocolo (CRC = XOR dos bytes anteriores):
 *   servo: comando e resposta de 6 bytes [ID, pos_H, pos_L, potência, zona morta, CRC]
 *   motor: comando de 6 bytes [ID, modo, vel, giro_H, giro_L, CRC],
 *          resposta de 8 bytes [ID, modo, estado, pulsos int32 BE, CRC]
 *   broadcast: ID 254 nos servos e ID 0 (modos duplos) nos motores, sem resposta.
 *
 * Cuidados com servos e motores no mesmo fio (tratados aqui):
 *   - 2 ms de fio livre entre um comando e outro: o motor pula 8 bytes depois de um
 *     comando para outra placa e o servo enquadra de 6 em 6;
 *   - os IDs 0 e 254 não são usados para falar com uma placa só: o servo com ID 0
 *     obedeceria o broadcast dos motores, e o motor com ID 254 o dos servos.
 *
 * Uso (esperando a resposta):
 *   #define SUPORTE_BARRAMENTO 1
 *   #include "brickSimples.h"
 *   barramento.inicializa();
 *   barramento.procura();                       // lista no monitor serial quem está no fio
 *   uint8_t cmd[6] = {70, 0x02, 0x00, 255, 5};  // servo 70 para a posição 512
 *   uint8_t resp[6];
 *   if (barramento.transacao(cmd, resp, 6) == Barramento::OK) { ... }
 *
 * Uso em segundo plano (o programa segue enquanto a resposta chega):
 *   barramento.pedido(cmd, 6);
 *   ...
 *   Barramento::Resultado r = barramento.resposta(resp);   // AGUARDANDO até terminar
 *
 * Conflitos: a S2 fica só para o barramento (sem servo comum, LED, buzzer ou sensor de
 * um fio nela). Enquanto envia, as interrupções ficam desligadas: os servos comuns são
 * protegidos pela janela do Timer2 (janelaServo.h); voz e música dão um estalo.
 * Para gravar pelo ISP, tire o cabo do barramento (o PB4 é o MISO).
 */
#ifndef _BARRAMENTO_H_
#define _BARRAMENTO_H_

#include <Arduino.h>
#include <avr/pgmspace.h>
#include "janelaServo.h"

#if F_CPU != 16000000L
#error "barramento.h: o envio por software foi contado para 16 MHz"
#endif

/* Registradores da USART1 do ATmega328PB. Compilando para ATmega328P (Blockly) eles
 * não existem nos arquivos do compilador, mas existem no chip. */
#ifndef UCSR1A
#define UCSR1A  _SFR_MEM8(0xC8)
#define UCSR1B  _SFR_MEM8(0xC9)
#define UCSR1C  _SFR_MEM8(0xCA)
#define UBRR1L  _SFR_MEM8(0xCC)
#define UBRR1H  _SFR_MEM8(0xCD)
#define UDR1    _SFR_MEM8(0xCE)
#define U2X1    1
#define UPE1    2
#define DOR1    3
#define FE1     4
#define RXC1    7
#define RXEN1   4
#define TXEN1   3
#define RXCIE1  7
#define UCSZ10  1
#define UCSZ11  2
#endif
/* PRR0 do 328PB (no 328P é o PRR, no mesmo endereço): bit 4 desliga a USART1 */
#define BARRAMENTO_PRR0      _SFR_MEM8(0x64)
#define BARRAMENTO_PRUSART1  4

#define BARRAMENTO_PINO_BIT  4      /* PB4 */
#define BARRAMENTO_ENDERECO_VETOR_RX 0x70   /* vetor 28 do 328PB, em bytes */

/* Vetor da recepção da USART1 (veja o comentário do começo) */
#ifdef USART1_RX_vect
#define BARRAMENTO_VETOR_RX USART1_RX_vect
#else
asm(".section .vectors,\"ax\",@progbits\n\t"
    "jmp __bad_interrupt\n\t"   /* 26: TWI1 do 328PB */
    "jmp __bad_interrupt\n\t"   /* 27: PCINT3 do 328PB */
    "jmp __vector_28\n\t"       /* 28: USART1_RX do 328PB */
    ".previous\n\t");
#define BARRAMENTO_VETOR_RX __vector_28
#endif
extern "C" void BARRAMENTO_VETOR_RX(void);

/* Envia um byte no PB4 (8N1, 250000 baud a 16 MHz). Chamar com as interrupções desligadas
 * e o PB4 já como saída. lo/hi = PORTB com o bit 4 em 0/1.
 * Tempos (ciclos, a partir do fim do OUT do bit de início): cada bit de dado muda a saída em
 * 63 + 64*k (bit 0) ou 65 + 64*k (bit 1), no máximo 1 ciclo do ideal, sem acumular erro; o bit
 * de parada começa em 574 (ideal 576) e fica no mínimo 63 ciclos.
 * Conferido por ferramentas/teste_barramento/teste_tempo_bits.py. */
static inline void barramentoEnviaByte(uint8_t b, uint8_t lo, uint8_t hi) {
    uint8_t n, d;
    asm volatile(
        "out  %[porta], %[lo]  \n\t"   /* bit de início */
        "ldi  %[n], 8          \n\t"   /* 1 */
        "ldi  %[d], 20         \n\t"   /* 1 */
        "1: dec %[d]           \n\t"   /* 3*20-1 = 59 */
        "brne 1b               \n\t"
        "2: sbrs %[b], 0       \n\t"   /* bit de dado: 4 ciclos nos dois casos, sem pico */
        "out  %[porta], %[lo]  \n\t"
        "sbrc %[b], 0          \n\t"
        "out  %[porta], %[hi]  \n\t"
        "lsr  %[b]             \n\t"   /* 1 */
        "ldi  %[d], 18         \n\t"   /* 1 */
        "3: dec %[d]           \n\t"   /* 3*18-1 = 53 */
        "brne 3b               \n\t"
        "nop                   \n\t"   /* 2 */
        "nop                   \n\t"
        "dec  %[n]             \n\t"   /* 1 */
        "brne 2b               \n\t"   /* 2 (volta) = 64 por bit */
        "nop                   \n\t"
        "out  %[porta], %[hi]  \n\t"   /* bit de parada */
        "ldi  %[d], 21         \n\t"   /* 1 + 3*21-1 = 63 */
        "4: dec %[d]           \n\t"
        "brne 4b               \n\t"
        : [b] "+r"(b), [n] "=&d"(n), [d] "=&d"(d)
        : [porta] "I"(_SFR_IO_ADDR(PORTB)), [lo] "r"(lo), [hi] "r"(hi));
}

/* Buffer da recepção (enchido pela interrupção, ou pela consulta se ela não puder ser usada) */
#define BARRAMENTO_TAMANHO_BUFFER 16          /* potência de 2 */
static volatile uint8_t barramentoBuffer[BARRAMENTO_TAMANHO_BUFFER];
static volatile uint8_t barramentoEntrada = 0;   /* escrito só pela interrupção/consulta */
static volatile uint8_t barramentoSaida = 0;     /* escrito só pelo programa */
static volatile bool barramentoErroQuadro = false;

/* Tira da USART1 o que chegou. Na interrupção ou na consulta. */
static inline void barramentoPuxaByte() {
    uint8_t estado = UCSR1A;
    uint8_t dado = UDR1;
    if (estado & (_BV(FE1) | _BV(DOR1))) barramentoErroQuadro = true;
    uint8_t proximo = (barramentoEntrada + 1) & (BARRAMENTO_TAMANHO_BUFFER - 1);
    if (proximo != barramentoSaida) {
        barramentoBuffer[barramentoEntrada] = dado;
        barramentoEntrada = proximo;
    } else {
        barramentoErroQuadro = true;           /* buffer cheio: perdeu byte */
    }
}

ISR(BARRAMENTO_VETOR_RX) {
    barramentoPuxaByte();
}

class Barramento {
public:
    static const uint8_t ID_BROADCAST_SERVO = 254;
    static const uint8_t ID_BROADCAST_MOTOR = 0;
    static const uint8_t TAMANHO_COMANDO = 6;
    static const uint8_t TAMANHO_RESPOSTA_SERVO = 6;
    static const uint8_t TAMANHO_RESPOSTA_MOTOR = 8;
    static const uint8_t TAMANHO_MAXIMO_RESPOSTA = 8;

    enum Resultado : uint8_t {
        OK = 0,
        SEM_RESPOSTA,          /* nenhum byte dentro do tempo */
        RESPOSTA_INCOMPLETA,   /* chegaram menos bytes que o esperado */
        ERRO_CRC,
        ERRO_ID,               /* respondeu outro ID */
        ERRO_QUADRO,           /* bit de parada errado ou byte perdido (USART1) */
        FIO_OCUPADO,           /* o fio ficou em nível baixo antes do envio */
        NAO_INICIALIZADO,
        AGUARDANDO             /* pedido feito, resposta ainda chegando */
    };

    /* Ajustes (valores padrão pensados para servos e motores no mesmo fio) */
    uint16_t intervaloUs = 2000;     /* fio livre entre o fim de uma transação e o próximo envio */
    uint16_t esperaRespostaUs = 3000; /* até o primeiro byte da resposta */
    uint16_t entreBytesUs = 300;     /* entre um byte e outro da resposta */

    /* Contadores, para testes de bancada */
    uint16_t enviados = 0, respostasOk = 0, semResposta = 0, errosCrc = 0, errosQuadro = 0;

    void inicializa() {
        BARRAMENTO_PRR0 &= (uint8_t)~_BV(BARRAMENTO_PRUSART1);   /* liga a USART1 */
        UCSR1B = 0;                                     /* tudo desligado */
        UCSR1A = 0;                                     /* U2X1 = 0 */
        UCSR1C = _BV(UCSZ11) | _BV(UCSZ10);             /* 8N1 */
        UBRR1H = 0;
        UBRR1L = 3;                                     /* 16 MHz / (16 * 4) = 250000 */
        DDRB &= (uint8_t)~_BV(BARRAMENTO_PINO_BIT);     /* PB4 entrada */
        PORTB |= _BV(BARRAMENTO_PINO_BIT);              /* com pull-up */
        usaInterrupcao = vetorConfere();
        ligaRecepcao();
        fimUltimaUs = micros() - intervaloUs;
        estado = OK;
        inicializado = true;
    }

    bool estaInicializado() { return inicializado; }

    /* true se a recepção é pela interrupção (o normal); false se virou consulta */
    bool recepcaoPorInterrupcao() { return usaInterrupcao; }

    static uint8_t crc(const uint8_t *buf, uint8_t n) {
        uint8_t c = 0;
        for (uint8_t i = 0; i < n; i++) c ^= buf[i];
        return c;
    }

    /* Envia um comando de 6 bytes (o CRC em cmd[5] é calculado aqui) sem esperar resposta.
     * Para broadcast. Devolve OK, FIO_OCUPADO ou NAO_INICIALIZADO. */
    Resultado envia(uint8_t *cmd) {
        Resultado r = enviaComando(cmd);
        if (r == OK) estado = OK;
        return r;
    }

    /* Em segundo plano: envia o comando e já volta. A resposta (nResp bytes: 6 servo, 8 motor)
     * chega pela interrupção; consulte com resposta(). Devolve OK se o comando saiu. */
    Resultado pedido(uint8_t *cmd, uint8_t nResp) {
        if (nResp > TAMANHO_MAXIMO_RESPOSTA) nResp = TAMANHO_MAXIMO_RESPOSTA;
        Resultado r = enviaComando(cmd);
        if (r != OK) { estado = r; return r; }
        idPedido = cmd[0];
        esperados = nResp;
        recebidosPedido = 0;
        inicioUs = fimUltimaUs;
        ultimoByteUs = fimUltimaUs;
        estado = AGUARDANDO;
        return OK;
    }

    /* Resultado do último pedido(): AGUARDANDO enquanto a resposta chega; depois OK (resp
     * preenchido, CRC e ID conferidos) ou o erro. Pode ser chamada quantas vezes quiser. */
    Resultado resposta(uint8_t *resp = NULL) {
        if (estado == AGUARDANDO) atualizaPedido();
        if (estado == OK && resp) {
            for (uint8_t i = 0; i < esperados; i++) resp[i] = respostaRecebida[i];
        }
        return estado;
    }

    /* Quantos bytes chegaram no último pedido (para identificar servo x motor) */
    uint8_t recebidos() { return recebidosPedido; }

    /* Envia o comando e espera a resposta de nResp bytes (6 servo, 8 motor). Confere CRC e ID.
     * 'recebidos' (opcional) volta com quantos bytes chegaram. */
    Resultado transacao(uint8_t *cmd, uint8_t *resp, uint8_t nResp, uint8_t *nRecebidos = NULL) {
        Resultado r = pedido(cmd, nResp);
        while (r == OK && (r = resposta(resp)) == AGUARDANDO) { }
        if (nRecebidos) *nRecebidos = recebidosPedido;
        return r;
    }

    /* Pergunta "quem é você" para um ID sem mexer em nada: [ID, 9, 0, 0, 0].
     * O motor entende MODO_ATUALIZA (9) e responde 8 bytes; o servo vê a "posição" 2304,
     * fora da faixa, não se mexe e responde 6 bytes.
     * Devolve 'S' (servo), 'M' (motor) ou 0 (ninguém, ou resposta inválida). */
    char identifica(uint8_t id) {
        if (id == ID_BROADCAST_SERVO || id == ID_BROADCAST_MOTOR || id == 255) return 0;
        uint8_t cmd[TAMANHO_COMANDO] = {id, 9, 0, 0, 0, 0};
        uint8_t n = 0;
        transacao(cmd, NULL, TAMANHO_RESPOSTA_MOTOR, &n);
        const uint8_t *r = respostaRecebida;
        if (n == TAMANHO_RESPOSTA_MOTOR && r[0] == id && crc(r, 7) == r[7]) return 'M';
        if (n == TAMANHO_RESPOSTA_SERVO && r[0] == id && crc(r, 5) == r[5]) return 'S';
        return 0;
    }

    /* Varre os IDs 1 a 253 e escreve no monitor serial quem respondeu. Leva ~1,5 s. */
    uint8_t procura(Stream &saida = Serial) {
        uint8_t achados = 0;
        saida.println(F("Procurando placas no barramento (S2)..."));
        for (uint16_t id = 1; id <= 253; id++) {
            char tipo = identifica((uint8_t)id);
            if (tipo) {
                achados++;
                saida.print(tipo == 'S' ? F("  servo") : F("  motor"));
                saida.print(F(" no ID "));
                saida.println(id);
            }
        }
        saida.print(achados);
        saida.println(F(" placa(s) encontrada(s)."));
        return achados;
    }

    static const __FlashStringHelper *textoResultado(Resultado r) {
        switch (r) {
            case OK:                  return F("ok");
            case SEM_RESPOSTA:        return F("sem resposta");
            case RESPOSTA_INCOMPLETA: return F("resposta incompleta");
            case ERRO_CRC:            return F("erro de CRC");
            case ERRO_ID:             return F("respondeu outro ID");
            case ERRO_QUADRO:         return F("erro de quadro");
            case FIO_OCUPADO:         return F("fio ocupado (em nivel baixo)");
            case AGUARDANDO:          return F("aguardando resposta");
            default:                  return F("barramento nao inicializado");
        }
    }

private:
    bool inicializado = false;
    bool usaInterrupcao = false;
    Resultado estado = NAO_INICIALIZADO;
    uint8_t idPedido = 0, esperados = 0, recebidosPedido = 0;
    uint8_t respostaRecebida[TAMANHO_MAXIMO_RESPOSTA];
    uint32_t fimUltimaUs = 0, inicioUs = 0, ultimoByteUs = 0;

    /* O 0x70 da flash tem um JMP para a nossa interrupção? (JMP = 0x940C + endereço em palavras) */
    static bool vetorConfere() {
        uint16_t instrucao = pgm_read_word(BARRAMENTO_ENDERECO_VETOR_RX);
        uint16_t destino = pgm_read_word(BARRAMENTO_ENDERECO_VETOR_RX + 2);
        return instrucao == 0x940C && destino == (uint16_t)(&BARRAMENTO_VETOR_RX);
    }

    void ligaRecepcao() {
        barramentoSaida = barramentoEntrada;          /* esvazia o buffer */
        barramentoErroQuadro = false;
        UCSR1B = _BV(RXEN1) | (usaInterrupcao ? _BV(RXCIE1) : 0);
    }

    /* Tira do buffer o que chegou para o pedido atual e decide se ele terminou */
    void atualizaPedido() {
        if (!usaInterrupcao) {
            while (UCSR1A & _BV(RXC1)) barramentoPuxaByte();
        }
        uint32_t agora = micros();
        while (barramentoSaida != barramentoEntrada && recebidosPedido < esperados) {
            respostaRecebida[recebidosPedido++] = barramentoBuffer[barramentoSaida];
            barramentoSaida = (barramentoSaida + 1) & (BARRAMENTO_TAMANHO_BUFFER - 1);
            ultimoByteUs = agora;
        }
        if (recebidosPedido >= esperados) {
            terminaPedido();
        } else if (recebidosPedido == 0) {
            if ((uint32_t)(agora - inicioUs) > esperaRespostaUs) terminaPedido();
        } else if ((uint32_t)(agora - ultimoByteUs) > entreBytesUs) {
            terminaPedido();
        }
    }

    void terminaPedido() {
        fimUltimaUs = micros();
        uint8_t n = recebidosPedido;
        const uint8_t *r = respostaRecebida;
        if (barramentoErroQuadro) { errosQuadro++; estado = ERRO_QUADRO; }
        else if (n == 0) { semResposta++; estado = SEM_RESPOSTA; }
        else if (n < esperados) { semResposta++; estado = RESPOSTA_INCOMPLETA; }
        else if (crc(r, n - 1) != r[n - 1]) { errosCrc++; estado = ERRO_CRC; }
        else if (r[0] != idPedido) { estado = ERRO_ID; }
        else { respostasOk++; estado = OK; }
    }

    Resultado enviaComando(uint8_t *cmd) {
        if (!inicializado) return NAO_INICIALIZADO;
        if (estado == AGUARDANDO) {                   /* pedido anterior ainda aberto: fecha */
            while (estado == AGUARDANDO) atualizaPedido();
        }
        cmd[TAMANHO_COMANDO - 1] = crc(cmd, TAMANHO_COMANDO - 1);

        /* fio livre desde a última transação */
        while ((uint32_t)(micros() - fimUltimaUs) < intervaloUs) { }
        /* fio parado em nível alto (ninguém falando, sem curto) */
        uint32_t t0 = micros();
        while (!(PINB & _BV(BARRAMENTO_PINO_BIT))) {
            if ((uint32_t)(micros() - t0) > 1000) { fimUltimaUs = micros(); return FIO_OCUPADO; }
        }
        /* fora dos pulsos dos servos comuns: o envio desliga as interrupções por ~250 us */
        esperaJanelaServo(300);

        UCSR1B = 0;                                   /* receptor desligado: o PB4 pode ser saída */
        uint8_t sreg = SREG;
        cli();
        PORTB |= _BV(BARRAMENTO_PINO_BIT);            /* nível alto antes de virar saída */
        DDRB |= _BV(BARRAMENTO_PINO_BIT);
        uint8_t hi = PORTB | _BV(BARRAMENTO_PINO_BIT);
        uint8_t lo = hi & (uint8_t)~_BV(BARRAMENTO_PINO_BIT);
        for (uint8_t i = 0; i < TAMANHO_COMANDO; i++) barramentoEnviaByte(cmd[i], lo, hi);
        DDRB &= (uint8_t)~_BV(BARRAMENTO_PINO_BIT);   /* volta a entrada (pull-up continua) */
        ligaRecepcao();                               /* pronto para a resposta */
        SREG = sreg;
        enviados++;
        fimUltimaUs = micros();
        return OK;
    }
};

Barramento barramento;

#endif
