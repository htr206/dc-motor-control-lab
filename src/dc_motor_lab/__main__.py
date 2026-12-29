"""允许通过 ``python -m dc_motor_lab`` 运行命令行实验。"""

from .cli import main


if __name__ == "__main__":
    raise SystemExit(main())
