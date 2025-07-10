import serial
import struct
import time

SERIAL_PORT = 'COM3'  # 修改为你的串口号
BAUDRATE = 921600     # 修改为你的波特率
ADC_BUFFER_SIZE = 4000

def main():

    last_time = time.time()

    with serial.Serial(SERIAL_PORT, BAUDRATE, timeout=2) as ser:
        while True:
            sync = False
            header_bytes = bytearray()
            while not sync:
                b = ser.read(1)
                if not b:
                    print("Timeout waiting for header byte")
                    continue
                header_bytes += b
                if len(header_bytes) > 2:
                    header_bytes = header_bytes[-2:]
                if len(header_bytes) == 2:
                    header = struct.unpack('<H', header_bytes)[0]
                    if header == 0xFEFF:
                        sync = True
                        break

            start_time = time.perf_counter()
            adc_bytes = ser.read(ADC_BUFFER_SIZE * 2)
            elapsed = time.perf_counter() - start_time

            received_count = len(adc_bytes) // 2
            if received_count < ADC_BUFFER_SIZE:
                print(f"Timeout or incomplete ADC data: received {received_count}")
                continue
            adc_data = struct.unpack('<{}H'.format(ADC_BUFFER_SIZE), adc_bytes)

            print(f"{received_count:02d} pkgs | {elapsed*1000:.2f} ms | {(time.time() - last_time)*1000:.2f}ms | {adc_data[3800:3810]}")
            last_time = time.time()

if __name__ == '__main__':
    main()