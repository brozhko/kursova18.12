import argparse
import subprocess
import sys
import time


def build_obstacle_sdf(
    name: str, x: float, y: float, radius: float = 0.35, height: float = 3.0
) -> str:
    z = height / 2.0
    cyl = (
        f'<geometry><cylinder><radius>{radius}</radius>'
        f'<length>{height}</length></cylinder></geometry>'
    )
    return (
        f'<sdf version="1.9"><model name="{name}"><static>true</static>'
        f'<pose>{x} {y} {z} 0 0 0</pose><link name="l">'
        f'<collision name="c">{cyl}</collision>'
        f'<visual name="v">{cyl}'
        f'<material><ambient>0.1 0.8 0.2 1</ambient>'
        f'<diffuse>0.1 0.8 0.2 1</diffuse></material></visual></link></model></sdf>'
    )


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description='Створення динамічної перешкоди в Gazebo Sim під час польоту (сценарій T4).'
    )
    parser.add_argument(
        'world', nargs='?', default='r02_empty', help='Назва світу Gazebo (за замовч.: r02_empty)'
    )
    parser.add_argument(
        'x', nargs='?', type=float, default=-6.5, help='Координата X, м (за замовч.: -6.5)'
    )
    parser.add_argument(
        'y', nargs='?', type=float, default=-0.35, help='Координата Y, м (за замовч.: -0.35)'
    )
    parser.add_argument(
        '--radius', type=float, default=0.35, help='Радіус циліндричної перешкоди, м'
    )
    parser.add_argument('--name', default='', help='Імʼя моделі в Gazebo (за замовч. унікальне)')
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    model_name = args.name or f'dynamic_obs_{int(time.time()) % 10000}'
    sdf = build_obstacle_sdf(model_name, args.x, args.y, radius=args.radius)
    cmd = [
        'gz', 'service', '-s', f'/world/{args.world}/create',
        '--reqtype', 'gz.msgs.EntityFactory',
        '--reptype', 'gz.msgs.Boolean',
        '--timeout', '3000',
        '--req', f'sdf: {sdf!r}',
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    out = res.stdout.strip() or res.stderr.strip()
    print(f'[{model_name} @ ({args.x}, {args.y}), r={args.radius}м в {args.world}] -> {out}')
    return res.returncode


if __name__ == '__main__':
    sys.exit(main())
