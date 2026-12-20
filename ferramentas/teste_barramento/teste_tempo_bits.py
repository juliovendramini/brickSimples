"""Confere o tempo dos bits do envio por software do barramento (barramento.h).

Lê o assembly de barramentoEnviaByte() direto do barramento.h, simula ciclo a ciclo
(contagem de ciclos do AVR) para os 256 valores de byte e:
  - mede cada borda contra o ideal de 64 ciclos por bit (250000 baud a 16 MHz);
  - decodifica a forma de onda como a USART do AVR (16 amostras por bit, voto das
    amostras 8, 9 e 10) e compara com o byte enviado, também com o relógio da placa
    que recebe 2% mais rápido e 2% mais lento (o ATtiny1616 usa oscilador interno).

Rodar: python ferramentas/teste_barramento/teste_tempo_bits.py
"""
import os
import re
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
ARQUIVO = os.path.join(AQUI, '..', '..', 'barramento.h')
CICLOS_POR_BIT = 64          # 16 MHz / 250000
TOLERANCIA_BORDA = 3         # ciclos (~5% de um bit)


def le_assembly():
    texto = open(ARQUIVO, encoding='utf8').read()
    corpo = texto[texto.index('static inline void barramentoEnviaByte'):]
    corpo = corpo[:corpo.index(': [b]')]
    linhas = []
    for m in re.finditer(r'"([^"\\]*)\\n\\t"', corpo):
        linha = m.group(1).strip()
        if linha:
            linhas.append(linha)
    return linhas


def monta(linhas):
    """Lista de (rótulo ou None, instrução, operandos)."""
    programa = []
    for linha in linhas:
        rotulo = None
        m = re.match(r'(\d+):\s*(.*)', linha)
        if m:
            rotulo, linha = m.group(1), m.group(2)
        partes = linha.split(None, 1)
        instr = partes[0]
        ops = [o.strip() for o in partes[1].split(',')] if len(partes) > 1 else []
        programa.append((rotulo, instr, ops))
    return programa


def simula(programa, byte):
    """Devolve a lista de (ciclo, nível) das mudanças do PB4. Ciclo 0 = início do 1º OUT."""
    reg = {'%[b]': byte, '%[n]': 0, '%[d]': 0}
    sreg_z = False
    pino = 1
    ciclo = 0
    eventos = [(-1000, 1)]
    pc = 0

    def alvo(op):
        num, direcao = op[:-1], op[-1]
        if direcao == 'b':
            for i in range(pc, -1, -1):
                if programa[i][0] == num:
                    return i
        for i in range(pc + 1, len(programa)):
            if programa[i][0] == num:
                return i
        raise ValueError(op)

    while pc < len(programa):
        _, instr, ops = programa[pc]
        if instr == 'out':
            nivel = 0 if ops[1] == '%[lo]' else 1
            ciclo += 1
            if nivel != pino:
                eventos.append((ciclo, nivel))   # a saída muda no fim do ciclo do OUT
                pino = nivel
            pc += 1
        elif instr == 'ldi':
            reg[ops[0]] = int(ops[1], 0)
            ciclo += 1
            pc += 1
        elif instr == 'dec':
            reg[ops[0]] = (reg[ops[0]] - 1) & 0xFF
            sreg_z = reg[ops[0]] == 0
            ciclo += 1
            pc += 1
        elif instr == 'lsr':
            reg[ops[0]] >>= 1
            sreg_z = reg[ops[0]] == 0
            ciclo += 1
            pc += 1
        elif instr == 'nop':
            ciclo += 1
            pc += 1
        elif instr == 'brne':
            if not sreg_z:
                ciclo += 2
                pc = alvo(ops[0])
            else:
                ciclo += 1
                pc += 1
        elif instr in ('sbrs', 'sbrc'):
            bit = (reg[ops[0]] >> int(ops[1])) & 1
            pula = bit == 1 if instr == 'sbrs' else bit == 0
            if pula:
                ciclo += 2
                pc += 2
            else:
                ciclo += 1
                pc += 1
        else:
            raise ValueError('instrução não simulada: ' + instr)
    return eventos, ciclo


def nivel_em(eventos, t):
    nivel = 1
    for ciclo, n in eventos:
        if ciclo <= t:
            nivel = n
        else:
            break
    return nivel


def decodifica(eventos, fator):
    """USART do AVR: detecta a borda de descida, amostra 16x por bit, voto de 8, 9 e 10."""
    passo = CICLOS_POR_BIT * fator / 16.0
    inicio = next(c for c, n in eventos if n == 0 and c >= 0)
    bits = []
    for k in range(10):                       # início, 8 dados, parada
        amostras = [nivel_em(eventos, inicio + (16 * k + s) * passo) for s in (7, 8, 9)]
        bits.append(1 if sum(amostras) >= 2 else 0)
    if bits[0] != 0 or bits[9] != 1:
        return None
    return sum(b << i for i, b in enumerate(bits[1:9]))


def main():
    programa = monta(le_assembly())
    pior = 0
    for byte in range(256):
        eventos, total = simula(programa, byte)
        # bordas: o nível do bit k (0 = início, 1..8 = dados, 9 = parada) deve começar em 64*k
        esperado = [0] + [(byte >> i) & 1 for i in range(8)] + [1]
        for t_ciclo, nivel in eventos[1:]:
            k = round(t_ciclo / CICLOS_POR_BIT)
            erro = t_ciclo - k * CICLOS_POR_BIT
            assert esperado[k] == nivel, (byte, t_ciclo, nivel)
            pior = max(pior, abs(erro))
            assert abs(erro) <= TOLERANCIA_BORDA, 'byte 0x%02X: borda em %d (bit %d, erro %d)' % (byte, t_ciclo, k, erro)
        parada = max(c for c, n in eventos if n == 1)
        assert total - parada >= CICLOS_POR_BIT - 1, 'bit de parada curto: %d' % (total - parada)
        for fator in (1.0, 1.02, 0.98):
            lido = decodifica(eventos, fator)
            assert lido == byte, 'byte 0x%02X lido como %r com relógio x%.2f' % (byte, lido, fator)
    print('OK: 256 bytes, pior borda a %d ciclo(s) do ideal (%.1f%% de um bit),'
          ' decodificados com o relógio da placa a 98%%, 100%% e 102%%.' % (pior, 100.0 * pior / CICLOS_POR_BIT))
    return 0


if __name__ == '__main__':
    sys.exit(main())
