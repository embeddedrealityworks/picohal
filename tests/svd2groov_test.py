# Generator self-check, stdlib only: python3 tests/svd2groov_test.py
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts'))
import svd2groov  # noqa: E402


def field(name: str, bits: str, extra: str = '') -> str:
    return f'<field><name>{name}</name><bitRange>[{bits}]</bitRange>{extra}</field>'


def register(name: str, offset: int, fields: str) -> str:
    return (f'<register><name>{name}</name><addressOffset>{offset}</addressOffset>'
            f'<fields>{fields}</fields></register>')


CR = field('EN', '0:0') + field('MODE', '9:4') + field(
    'DONE', '31:31', '<access>read-only</access>') + field(
    'FLAG', '1:1', '<access>read-write</access>'
    '<modifiedWriteValues>oneToClear</modifiedWriteValues>')
SVD = '''<device><name>{chip}</name><cpu><nvicPrioBits>2</nvicPrioBits></cpu><peripherals>
<peripheral><name>UART0</name><baseAddress>0x40034000</baseAddress>
<interrupt><name>UART0_IRQ</name><value>20</value></interrupt>
<registers>{registers}</registers></peripheral>
<peripheral derivedFrom="UART0"><name>{second}</name><baseAddress>0x40038000</baseAddress>
<interrupt><name>UART1_IRQ</name><value>21</value></interrupt></peripheral>
</peripherals></device>'''


def parse(registers: str, chip: str = 'RP1', second: str = 'UART1') -> tuple:
    with tempfile.TemporaryDirectory() as tmp:
        svd = Path(tmp) / 'chip.svd'
        svd.write_text(SVD.format(registers=registers, chip=chip, second=second))
        return svd2groov.parse_svd(str(svd))


one = parse(register('CR', 0, CR) + register('CR2', 4, CR))
two = parse(register('CR', 0, CR), 'RP2', 'UART7')
with tempfile.TemporaryDirectory() as tmp:
    names = {p.name for _, _, ps in (one, two) for p in ps}
    svd2groov.generate(*one, names, Path(tmp))
    root = Path(tmp) / 'rp1/include/pico'
    uart, chip = (root / 'peripherals/uart.hpp').read_text(), (root / 'chip.hpp').read_text()

# The fields from the top down, the gaps between them reserved.
fields = [line.strip() for line in uart.split('groov::field<')[1:]]
assert [f.split('"')[1] for f in fields] == [
    'done', 'reserved1', 'mode', 'reserved0', 'flag', 'en'], fields
assert 'common::bit_flag, 31, 31, common::access::ro' in fields[0]
assert 'std::uint32_t, 30, 10' in fields[1] and 'std::uint8_t, 9, 4>' in fields[2]
assert 'common::bit_flag, 1, 1, common::access::rc_w1' in fields[4]
assert 'common::bit_enable, 0, 0>' in fields[5]
# Equal registers share a template, derived peripherals a group.
assert uart.count('using uart_cr') == 1 and 'uart_cr_tt<"cr2", baseaddress, 0x4>' in uart
assert '''instance<"uart1", 0x4003'8000, peripherals::uart_t> uart1{}''' in chip
assert 'absent uart7{}' in chip and 'absent uart1' not in chip
assert 'nvic_prio_bits = 2' in chip and '{"uart1_irq", 21}' in chip

try:
    parse(register('CR', 0, field('A', '4:0') + field('B', '7:4')))
except SystemExit:
    pass
else:
    raise AssertionError('overlapping fields were not rejected')
