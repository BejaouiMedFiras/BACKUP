#!/usr/bin/env python3
"""
fix_rs485_gpio.py — Patch automatique dynamixel_driver.py
Ajoute le contrôle GPIO18 (DE/RE RS485) manquant.
"""

import sys
import os
import shutil
from datetime import datetime

DRIVER_PATH = '/root/ros2_ws/src/dynamixel_motors/dynamixel_motors/dynamixel_driver.py'

# ─────────────────────────────────────────────────────────────────────
# BLOC GPIO à injecter après les imports
# ─────────────────────────────────────────────────────────────────────
GPIO_BLOCK = '''
# ════════════════════════════════════════════
# GPIO DE/RE RS485 — Jetson Nano (sysfs)
# Pin DE+RE du module RS485 côté Jetson → GPIO18 (Board pin 18)
# HIGH = TX (émettre)   LOW = RX (écouter)
# ════════════════════════════════════════════
import os as _os

_RS485_DIR_PIN  = '18'
_RS485_GPIO_DIR = f'/sys/class/gpio/gpio{_RS485_DIR_PIN}'
_RS485_GPIO_VAL = f'{_RS485_GPIO_DIR}/value'

def _rs485_init():
    """Initialise GPIO18 en sortie, défaut = RX (LOW)."""
    if not _os.path.exists(_RS485_GPIO_DIR):
        try:
            with open('/sys/class/gpio/export', 'w') as f:
                f.write(_RS485_DIR_PIN)
            import time as _t; _t.sleep(0.15)
        except OSError as e:
            print(f'[RS485] GPIO export erreur: {e}')
            return
    try:
        with open(f'{_RS485_GPIO_DIR}/direction', 'w') as f:
            f.write('out')
        _rs485_rx()
        print(f'[RS485] GPIO{_RS485_DIR_PIN} initialisé (DE/RE LOW=RX)')
    except OSError as e:
        print(f'[RS485] GPIO direction erreur: {e}')

def _rs485_tx():
    """Active l'émission (DE/RE HIGH)."""
    try:
        with open(_RS485_GPIO_VAL, 'w') as f:
            f.write('1')
    except OSError:
        pass

def _rs485_rx():
    """Active la réception (DE/RE LOW)."""
    try:
        with open(_RS485_GPIO_VAL, 'w') as f:
            f.write('0')
    except OSError:
        pass

'''

# ─────────────────────────────────────────────────────────────────────
# Nouvelles méthodes _w1 / _w2 / _w4 avec toggle GPIO
# ─────────────────────────────────────────────────────────────────────
NEW_W1 = '''    def _w1(self, sid: int, addr: int, val: int) -> bool:
        try:
            _rs485_tx()
            r, _ = self.pkt.write1ByteTxRx(self.ph, sid, addr, val & 0xFF)
            _rs485_rx()
            ok = (r == COMM_SUCCESS)
            if not ok:
                print(f'[DXL ERR] W1 S{sid}@{addr}: {self.pkt.getTxRxResult(r)}')
            return ok
        except Exception as e:
            _rs485_rx()
            print(f'[DXL ERR] W1 exception: {e}')
            return False
'''

NEW_W2 = '''    def _w2(self, sid: int, addr: int, val: int) -> bool:
        try:
            _rs485_tx()
            r, _ = self.pkt.write2ByteTxRx(self.ph, sid, addr, val & 0xFFFF)
            _rs485_rx()
            ok = (r == COMM_SUCCESS)
            if not ok:
                print(f'[DXL ERR] W2 S{sid}@{addr}: {self.pkt.getTxRxResult(r)}')
            return ok
        except Exception as e:
            _rs485_rx()
            print(f'[DXL ERR] W2 exception: {e}')
            return False
'''

NEW_W4 = '''    def _w4(self, sid: int, addr: int, val: int) -> bool:
        try:
            _rs485_tx()
            r, _ = self.pkt.write4ByteTxRx(self.ph, sid, addr, val & 0xFFFFFFFF)
            _rs485_rx()
            ok = (r == COMM_SUCCESS)
            if not ok:
                print(f'[DXL ERR] W4 S{sid}@{addr}: {self.pkt.getTxRxResult(r)}')
            return ok
        except Exception as e:
            _rs485_rx()
            print(f'[DXL ERR] W4 exception: {e}')
            return False
'''

# ─────────────────────────────────────────────────────────────────────
# Nouvelle méthode _read_one_nolock avec toggle GPIO
# ─────────────────────────────────────────────────────────────────────
# On remplace l'appel readTxRx (ou read1/2/4ByteTxRx) en ajoutant le toggle
# autour. On cherche le pattern générique dans _read_one_nolock.

READ_OLD = '''            self.ph, sid, READ_START, READ_LEN)'''

READ_NEW = '''            self.ph, sid, READ_START, READ_LEN)'''
# NOTE : la lecture sera wrappée via _read_one_nolock patch ci-dessous

# ─────────────────────────────────────────────────────────────────────
def patch_read_one(content: str) -> str:
    """
    Enveloppe l'appel readTxRx dans _read_one_nolock avec _rs485_tx/rx.
    Cherche le pattern : result = self.pkt.readTxRx(...)
    """
    old = (
        'result = self.pkt.readTxRx(\n'
        '            self.ph, sid, READ_START, READ_LEN)'
    )
    new = (
        '_rs485_tx()\n'
        '            result = self.pkt.readTxRx(\n'
        '            self.ph, sid, READ_START, READ_LEN)\n'
        '            _rs485_rx()'
    )
    if old in content:
        content = content.replace(old, new)
        print('  [OK] _read_one_nolock : GPIO tx/rx ajouté')
    else:
        # Cherche variante avec data,result
        old2 = 'data, result, _ = self.pkt.readTxRx('
        if old2 in content:
            content = content.replace(
                old2,
                '_rs485_tx()\n            data, result, _ = self.pkt.readTxRx('
            )
            # Ajouter rx après la ligne
            content = content.replace(
                '_rs485_tx()\n            data, result, _ = self.pkt.readTxRx(',
                '_rs485_tx()\n            data, result, _ = self.pkt.readTxRx('
            )
            print('  [OK] _read_one_nolock variante : GPIO tx ajouté')
        else:
            print('  [WARN] Pattern readTxRx non trouvé — patch manuel requis')
    return content

# ─────────────────────────────────────────────────────────────────────
def patch_read_bulk(content: str) -> str:
    """
    Wrapping générique : toute ligne contenant readTxRx dans _read_one_nolock.
    """
    lines = content.split('\n')
    out   = []
    in_read_fn = False
    i = 0
    while i < len(lines):
        line = lines[i]
        if 'def _read_one_nolock' in line:
            in_read_fn = True
        elif in_read_fn and line.startswith('    def '):
            in_read_fn = False

        if in_read_fn and 'readTxRx' in line and '_rs485_tx' not in lines[i-1]:
            indent = len(line) - len(line.lstrip())
            sp = ' ' * indent
            out.append(f'{sp}_rs485_tx()')
            out.append(line)
            # Cherche la fin de l'appel (peut être multi-ligne)
            while not line.rstrip().endswith(')') and i + 1 < len(lines):
                i += 1
                line = lines[i]
                out.append(line)
            out.append(f'{sp}_rs485_rx()')
            i += 1
            continue

        out.append(line)
        i += 1
    return '\n'.join(out)

# ─────────────────────────────────────────────────────────────────────
def patch_startup_ping(content: str) -> str:
    """Ajoute _rs485_init() + GPIO toggle dans _startup_ping."""
    old = "    def _startup_ping(self):\n        print('[DXL] Ping initial...')"
    new = ("    def _startup_ping(self):\n"
           "        _rs485_init()   # ← init GPIO DE/RE\n"
           "        print('[DXL] Ping initial...')")
    if old in content:
        content = content.replace(old, new)
        print('  [OK] _startup_ping : _rs485_init() ajouté')
    else:
        print('  [WARN] _startup_ping pattern non trouvé')

    # Toggle GPIO autour de ping()
    old_ping = "            model, result, _ = self.pkt.ping(self.ph, sid)"
    new_ping = ("            _rs485_tx()\n"
                "            model, result, _ = self.pkt.ping(self.ph, sid)\n"
                "            _rs485_rx()")
    if old_ping in content:
        content = content.replace(old_ping, new_ping)
        print('  [OK] ping() : GPIO tx/rx ajouté')
    else:
        print('  [WARN] ping() pattern non trouvé')

    return content

# ─────────────────────────────────────────────────────────────────────
def patch_w_methods(content: str) -> str:
    """Remplace les méthodes _w1/_w2/_w4 complètes."""

    # Patterns à trouver (tels qu'ils apparaissent dans le fichier)
    patterns = {
        '_w1': None,
        '_w2': None,
        '_w4': None,
    }

    lines  = content.split('\n')
    starts = {}
    ends   = {}

    for idx, line in enumerate(lines):
        for mname in patterns:
            if f'def {mname}(self,' in line:
                starts[mname] = idx

    # Trouver la fin de chaque méthode (prochain def au même niveau)
    for mname, start in starts.items():
        for idx in range(start + 1, len(lines)):
            if lines[idx].startswith('    def ') or lines[idx].startswith('# '):
                ends[mname] = idx
                break
        else:
            ends[mname] = len(lines)

    replacements = {'_w1': NEW_W1, '_w2': NEW_W2, '_w4': NEW_W4}

    # Reconstruire en remplaçant les blocs
    result = lines[:]
    offset = 0
    for mname in ['_w1', '_w2', '_w4']:
        if mname not in starts:
            print(f'  [WARN] {mname} non trouvé')
            continue
        s = starts[mname] + offset
        e = ends[mname]   + offset
        new_lines = replacements[mname].split('\n')
        result = result[:s] + new_lines + result[e:]
        offset += len(new_lines) - (e - s)
        print(f'  [OK] {mname} remplacé ({e-s} → {len(new_lines)} lignes)')

    return '\n'.join(result)

# ─────────────────────────────────────────────────────────────────────
def inject_gpio_block(content: str) -> str:
    """Injecte le bloc GPIO après les imports (avant class CT:)."""
    marker = 'class CT:'
    if marker not in content:
        print('  [WARN] Marqueur "class CT:" non trouvé')
        return content
    idx = content.index(marker)
    content = content[:idx] + GPIO_BLOCK + content[idx:]
    print('  [OK] Bloc GPIO injecté avant class CT:')
    return content

# ─────────────────────────────────────────────────────────────────────
def already_patched(content: str) -> bool:
    return '_rs485_tx' in content or '_rs485_init' in content

# ─────────────────────────────────────────────────────────────────────
def main():
    print('=' * 60)
    print('  FIX RS485 GPIO — dynamixel_driver.py')
    print('=' * 60)

    if not os.path.exists(DRIVER_PATH):
        print(f'[ERREUR] Fichier non trouvé: {DRIVER_PATH}')
        sys.exit(1)

    with open(DRIVER_PATH, 'r') as f:
        content = f.read()

    if already_patched(content):
        print('[INFO] Fichier déjà patché (_rs485_tx trouvé). Abandon.')
        sys.exit(0)

    # Backup
    ts     = datetime.now().strftime('%Y%m%d_%H%M%S')
    backup = DRIVER_PATH + f'.bak_{ts}'
    shutil.copy2(DRIVER_PATH, backup)
    print(f'[OK] Backup : {backup}')
    print()

    print('[1/4] Injection bloc GPIO...')
    content = inject_gpio_block(content)

    print('[2/4] Patch _startup_ping + ping()...')
    content = patch_startup_ping(content)

    print('[3/4] Remplacement _w1/_w2/_w4...')
    content = patch_w_methods(content)

    print('[4/4] Patch _read_one_nolock (readTxRx)...')
    content = patch_read_bulk(content)

    with open(DRIVER_PATH, 'w') as f:
        f.write(content)

    print()
    print('=' * 60)
    print('  PATCH TERMINÉ')
    print('=' * 60)
    print()
    print('Prochaines étapes :')
    print('  1. cd /root/ros2_ws')
    print('  2. colcon build --packages-select dynamixel_motors')
    print('  3. source install/setup.bash')
    print('  4. ros2 run dynamixel_motors dynamixel_node')
    print()
    print(f'En cas de problème, restaurer avec :')
    print(f'  cp {backup} {DRIVER_PATH}')

if __name__ == '__main__':
    main()
