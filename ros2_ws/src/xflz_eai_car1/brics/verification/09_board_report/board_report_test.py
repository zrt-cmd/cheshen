#!/usr/bin/env python3
"""实时显示 STM32 下位机通过串口上报的数据

用法:
    python3 board_report_test.py
    python3 board_report_test.py --port /dev/car1_stm32 --baud 1000000
    python3 board_report_test.py --query-rate 1
    python3 board_report_test.py --only-servos --query-rate 1
"""

import argparse
import sys
import time
from pathlib import Path


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/car1_stm32', help='串口设备')
    parser.add_argument('--baud', type=int, default=1000000, help='波特率')
    parser.add_argument('--rate', type=float, default=100.0, help='主循环频率 Hz')
    parser.add_argument('--query-rate', type=float, default=0.0,
                        help='主动查询 0x08 舵机状态的频率 Hz；0 表示只被动接收')
    parser.add_argument('--only-servos', action='store_true',
                        help='只显示 0x08 全舵机状态帧')
    return parser.parse_args()


def format_float(value):
    return f'{value:+.3f}'


def main():
    args = parse_args()

    driver_path = Path(__file__).resolve().parents[3] / 'driver/car1_base_driver'
    sys.path.insert(0, str(driver_path))
    from car1_base_driver.board_sdk import Board

    board = Board(device=args.port, baudrate=args.baud)
    board.enable_reception()

    imu_count = 0
    battery_count = 0
    button_count = 0
    gamepad_count = 0
    servo_states_count = 0
    last_stats_time = time.time()
    period = 1.0 / args.rate
    next_query_time = time.time() if args.query_rate > 0 else None

    print(f'>>> 开始监听 {args.port} @ {args.baud}bps，Ctrl+C 退出')
    print('>>> 只读取上报数据，不会发送电机/舵机运动控制命令')
    if args.query_rate > 0:
        print(f'>>> 主动查询 0x08 舵机状态: {args.query_rate} Hz')

    try:
        while True:
            loop_start = time.time()
            stamp = time.strftime('%H:%M:%S')

            if next_query_time is not None and loop_start >= next_query_time:
                board.bus_servo_request_all_states()
                next_query_time = loop_start + 1.0 / args.query_rate

            if not args.only_servos:
                imu = board.get_imu()
                if imu is not None:
                    imu_count += 1
                    ax, ay, az, gx, gy, gz = imu
                    print(f'{stamp} IMU     acc=({format_float(ax)}, '
                          f'{format_float(ay)}, {format_float(az)}) '
                          f'gyr=({format_float(gx)}, {format_float(gy)}, {format_float(gz)})')

                battery = board.get_battery()
                if battery is not None:
                    battery_count += 1
                    print(f'{stamp} BATTERY {battery} mV ({battery / 1000.0:.2f} V)')

                button = board.get_button()
                if button is not None:
                    button_count += 1
                    button_id, state = button
                    print(f'{stamp} BUTTON  id={button_id} state={state}')

                gamepad = board.get_gamepad()
                if gamepad is not None:
                    gamepad_count += 1
                    axes, buttons = gamepad
                    axes_text = ', '.join(f'{value:+.2f}' for value in axes)
                    buttons_text = ''.join(str(value) for value in buttons)
                    print(f'{stamp} GAMEPAD axes=[{axes_text}] buttons={buttons_text}')

            servo_states = board.get_bus_servo_states()
            if servo_states is not None:
                servo_states_count += 1
                if servo_states:
                    states_text = ' | '.join(
                        f'ID{state["id"]}:pwm={state["pwm"]},'
                        f'temp={state["temp"]}C,volt={state["voltage"]:.1f}V,'
                        f'ok={int(state["valid"])}'
                        for state in servo_states
                    )
                    print(f'{stamp} SERVOS  {states_text}')

            now = time.time()
            if now - last_stats_time >= 1.0:
                if args.only_servos:
                    print(f'{stamp} RATE    servo_states={servo_states_count}/s')
                else:
                    print(f'{stamp} RATE    imu={imu_count}/s battery={battery_count}/s '
                          f'button={button_count}/s gamepad={gamepad_count}/s '
                          f'servo_states={servo_states_count}/s')
                    imu_count = 0
                    battery_count = 0
                    button_count = 0
                    gamepad_count = 0
                servo_states_count = 0
                last_stats_time = now

            sleep_time = period - (time.time() - loop_start)
            if sleep_time > 0:
                time.sleep(sleep_time)
    except KeyboardInterrupt:
        print('\n>>> 已停止')
    finally:
        board.enable_reception(False)
        board.port.close()


if __name__ == '__main__':
    main()
