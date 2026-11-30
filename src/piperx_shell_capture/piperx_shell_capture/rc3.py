"""RC3 command entry point; importing this module never connects to hardware."""
from .cli import rc3_main

if __name__ == '__main__':
    raise SystemExit(rc3_main())
