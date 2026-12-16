#!/usr/bin/env python3
"""Flash the bundled A-only STM32 image. Default is an offline hash check."""
from pathlib import Path
import argparse,hashlib,importlib.metadata,sys
ROOT=Path(__file__).resolve().parent
IMAGE=ROOT/'firmware/cf2.bin'
EXPECTED='2e167da8da1b1caaf6a3df9d7eb07ae4f12d7150e916ab85a1095fa2fae7fb40'
SIZE=318384

def verify_image(path=IMAGE):
    data=path.read_bytes()
    if len(data)!=SIZE or hashlib.sha256(data).hexdigest()!=EXPECTED:
        raise ValueError('Image is not the original landing_a_log build. Obtain a clean package.')
    print('OK: landing_a_log (profile 1), 318384 bytes, SHA256 '+EXPECTED)

def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    action=parser.add_mutually_exclusive_group()
    action.add_argument('--check',action='store_true',help='Offline image check (default)')
    action.add_argument('--flash',action='store_true',help='Actually flash STM32 over Crazyradio')
    parser.add_argument('--warm',metavar='RADIO_URI',help='Optional URI of running aircraft')
    args=parser.parse_args(argv)
    if args.warm and (not args.flash or not args.warm.startswith('radio://')):
        parser.error('--warm requires --flash and a radio:// URI')
    try:
        verify_image()
        if not args.flash:
            print('Check only: no USB/radio access or firmware writes.');return 0
        if sys.version_info<(3,10):raise RuntimeError('Python 3.10+ required')
        if importlib.metadata.version('cflib')!='0.1.34':raise RuntimeError('Run setup_tools.py and use its .venv Python (cflib 0.1.34)')
        import cflib.crtp
        from cflib.bootloader import Bootloader,Target
        cflib.crtp.init_drivers()
        print('Flashing A / profile 1: cf2 STM32 firmware only.')
        if not args.warm:print('Use Crazyflie cold bootloader mode; start it during the scan if necessary.')
        loader=Bootloader(args.warm)
        try:loader.flash_full(None,str(IMAGE),bool(args.warm),[Target('cf2','stm32','fw',[],[])])
        finally:loader.close()
        print('Flash operation completed. Verify aircraft reboot. No landing trigger was sent.')
        return 0
    except KeyboardInterrupt:
        print('Interrupted: firmware may be incomplete; retry in cold bootloader mode.',file=sys.stderr);return 130
    except Exception as exc:
        print('FAILED: '+str(exc),file=sys.stderr);return 1
if __name__=='__main__':raise SystemExit(main())
