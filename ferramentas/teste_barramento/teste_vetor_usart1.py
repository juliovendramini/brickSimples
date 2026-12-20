"""Confere o vetor da recepção da USART1 (barramento.h) nas duas placas.

Compila exemplos/barramento_teste.ino para:
  - ATmega328P (como o Blockly@rduino compila: arduino:avr:nano:cpu=atmega328), em que o
    barramento.h acrescenta 3 entradas na tabela de vetores;
  - ATmega328PB (como o Arduino IDE do laboratório: arduino:avr:nano328pb:cpu=atmega328),
    em que a tabela já tem o vetor 28.
E confere no .elf que o endereço 0x70 (vetor 28 do 328PB) tem um JMP para __vector_28 e que
as entradas 26 e 27 vão para __bad_interrupt: é o que o Barramento::inicializa() confere no
chip antes de ligar a interrupção.

Precisa do arduino-cli e dos núcleos instalados. Caminhos (mude pelas variáveis de ambiente):
  ARDUINO_CLI     arduino-cli.exe (padrão: o do Blockly@rduino em Downloads)
  DADOS_BLOCKLY   pasta de dados com arduino:avr 1.8.3 (padrão: a do Blockly@rduino)
  DADOS_IDE       pasta de dados com a placa nano328pb (padrão: %LOCALAPPDATA%/Arduino15)
Sem as ferramentas, o teste é pulado.

Rodar: python ferramentas/teste_barramento/teste_vetor_usart1.py
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

AQUI = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.normpath(os.path.join(AQUI, '..', '..'))
HOME = os.path.expanduser('~')
BLOCKLY = os.path.join(HOME, 'Downloads', 'BlocklyArduino_AIO_Joel', 'B@electron', 'arduino')
CLI = os.environ.get('ARDUINO_CLI', os.path.join(BLOCKLY, 'arduino-cli.exe'))
DADOS_BLOCKLY = os.environ.get('DADOS_BLOCKLY', BLOCKLY)
DADOS_IDE = os.environ.get('DADOS_IDE', os.path.join(os.environ.get('LOCALAPPDATA', ''), 'Arduino15'))
PLACAS = [
    ('328P (Blockly)', 'arduino:avr:nano:cpu=atmega328', DADOS_BLOCKLY),
    ('328PB (IDE)', 'arduino:avr:nano328pb:cpu=atmega328', DADOS_IDE),
]


def acha_objdump(dados):
    for raiz, _, arquivos in os.walk(os.path.join(dados, 'packages', 'arduino', 'tools', 'avr-gcc')):
        if 'avr-objdump.exe' in arquivos or 'avr-objdump' in arquivos:
            nome = 'avr-objdump.exe' if 'avr-objdump.exe' in arquivos else 'avr-objdump'
            return os.path.join(raiz, nome)
    return None


def compila(temp, nome, fqbn, dados):
    sketch = os.path.join(temp, 'barramento_teste')
    os.makedirs(sketch, exist_ok=True)
    for f in os.listdir(LIB):
        if f.endswith(('.h', '.cpp')):
            shutil.copy(os.path.join(LIB, f), sketch)
    shutil.copy(os.path.join(LIB, 'exemplos', 'barramento_teste.ino'), os.path.join(sketch, 'barramento_teste.ino'))
    usuario = os.path.join(temp, 'sketchbook')
    os.makedirs(usuario, exist_ok=True)
    yaml = os.path.join(temp, 'cli_%s.yaml' % fqbn.replace(':', '_'))
    with open(yaml, 'w') as f:
        f.write('directories:\n  data: %s\n  downloads: %s\n  user: %s\n' % (
            dados.replace('\\', '/'), os.path.join(dados, 'staging').replace('\\', '/'), usuario.replace('\\', '/')))
    build = os.path.join(temp, 'build_' + fqbn.split(':')[2])
    r = subprocess.run([CLI, 'compile', '--config-file', yaml, '-b', fqbn, '--build-path', build,
                        '--build-cache-path', build + '_cache', sketch], capture_output=True, text=True)
    assert r.returncode == 0, '%s: não compilou\n%s' % (nome, r.stdout + r.stderr)
    return os.path.join(build, 'barramento_teste.ino.elf')


def confere(nome, elf, objdump):
    saida = subprocess.run([objdump, '-d', '--start-address=0x64', '--stop-address=0x78', elf],
                           capture_output=True, text=True).stdout
    entradas = dict(re.findall(r'^\s+([0-9a-f]+):\s+(?:[0-9a-f]{2} ){4}\s+jmp\s+\S+\s+;\s+\S+\s+<(\w+)>', saida, re.M))
    assert entradas.get('70') == '__vector_28', '%s: 0x70 não aponta para __vector_28\n%s' % (nome, saida)
    assert entradas.get('68') == '__bad_interrupt' and entradas.get('6c') == '__bad_interrupt', \
        '%s: entradas 26/27 erradas\n%s' % (nome, saida)


def main():
    if not os.path.isfile(CLI):
        print('PULADO: arduino-cli não encontrado (defina ARDUINO_CLI).')
        return 0
    temp = tempfile.mkdtemp(prefix='barramento_vetor_')
    try:
        for nome, fqbn, dados in PLACAS:
            objdump = acha_objdump(dados)
            if not objdump or not os.path.isdir(dados):
                print('PULADO: %s (núcleo não encontrado em %s)' % (nome, dados))
                continue
            confere(nome, compila(temp, nome, fqbn, dados), objdump)
            print('OK: %s - vetor 28 (0x70) aponta para a interrupção do barramento.' % nome)
    finally:
        shutil.rmtree(temp, ignore_errors=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
