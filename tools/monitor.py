import sys
import time
import argparse
import serial
import serial.tools.list_ports
import ctypes
import ctypes.wintypes
import msvcrt

# ARCHITECTURE SPECIFICATION:
# Logic Phase: Ultra-fast Windows Serial Monitor & Keyboard Input Receiver
# Rationale: Uses Win32 Toolhelp API for <1ms avrdude detection and msvcrt.kbhit() 
#            for zero-latency non-blocking keyboard input transmission to serial.

TH32CS_SNAPPROCESS = 0x00000002

class PROCESSENTRY32(ctypes.Structure):
    _fields_ = [
        ("dwSize", ctypes.wintypes.DWORD),
        ("cntUsage", ctypes.wintypes.DWORD),
        ("th32ProcessID", ctypes.wintypes.DWORD),
        ("th32DefaultHeapID", ctypes.POINTER(ctypes.wintypes.ULONG)),
        ("th32ModuleID", ctypes.wintypes.DWORD),
        ("cntThreads", ctypes.wintypes.DWORD),
        ("th32ParentProcessID", ctypes.wintypes.DWORD),
        ("pcPriClassBase", ctypes.wintypes.LONG),
        ("dwFlags", ctypes.wintypes.DWORD),
        ("szExeFile", ctypes.c_char * 260)
    ]

def is_upload_process_running():
    kernel32 = ctypes.windll.kernel32
    hSnapshot = kernel32.CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0)
    if hSnapshot == -1 or hSnapshot == 0xFFFFFFFF:
        return False
    
    pe32 = PROCESSENTRY32()
    pe32.dwSize = ctypes.sizeof(PROCESSENTRY32)
    
    if not kernel32.Process32First(hSnapshot, ctypes.byref(pe32)):
        kernel32.CloseHandle(hSnapshot)
        return False
    
    found = False
    target_procs = {b"avrdude.exe", b"platformio.exe"}
    
    while True:
        exe_name = pe32.szExeFile.lower()
        if exe_name in target_procs:
            found = True
            break
        if not kernel32.Process32Next(hSnapshot, ctypes.byref(pe32)):
            break
            
    kernel32.CloseHandle(hSnapshot)
    return found

def find_ch340_or_default(requested_port=None):
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        return None
    
    if requested_port:
        for p in ports:
            if p.device.upper() == requested_port.upper():
                return p.device

    for p in ports:
        if "CH340" in p.description.upper() or "ARDUINO" in p.description.upper():
            return p.device
            
    return ports[0].device

def main():
    parser = argparse.ArgumentParser(description="Smart Serial Monitor with Instant Port Yielding & Keyboard Input")
    parser.add_argument("-p", "--port", type=str, default=None, help="COM Port (e.g. COM9)")
    parser.add_argument("-b", "--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    args = parser.parse_args()

    port_name = find_ch340_or_default(args.port)
    if not port_name:
        print("[오류] 연결된 시리얼(COM) 포트를 찾을 수 없습니다.", file=sys.stderr)
        sys.exit(1)

    print(f"==========================================================")
    print(f" [Smart Serial Monitor] 타겟 포트: {port_name} | {args.baud} bps")
    print(f" [기능] 비동기 키보드 입력 전송 모드 활성화 ('d': 드라이빙, 's': 정지, 'c': 보정)")
    print(f"==========================================================")

    ser = None
    avrdude_was_running = False

    try:
        while True:
            # 1. Non-blocking Keyboard Input Handler
            if msvcrt.kbhit():
                ch = msvcrt.getch()
                if ch == b'\x03':  # Ctrl+C
                    raise KeyboardInterrupt
                if ser and ser.is_open:
                    ser.write(ch)
                    ser.flush()
                    # Echo typed char locally
                    try:
                        sys.stdout.write(f"\n[KEY INPUT -> SERIAL]: '{ch.decode('utf-8', errors='replace')}'\n")
                    except Exception:
                        pass
                    sys.stdout.flush()

            # 2. Check for upload processes instantly via ctypes
            if is_upload_process_running():
                if ser and ser.is_open:
                    ser.close()
                    print(f"\n[포트 양보] 업로드 프로세스(avrdude/platformio) 감지! {port_name} 포트 즉시 해제.")
                avrdude_was_running = True
                time.sleep(0.05)
                continue

            if ser is None or not ser.is_open:
                if avrdude_was_running:
                    print(f"[업로드 완료] {port_name} 포트 재연결 시도 중...")
                    time.sleep(0.4)  # Ensure avrdude completely releases COM port
                    avrdude_was_running = False

                try:
                    ser = serial.Serial(port_name, args.baud, timeout=0.1)
                    print(f"[연결됨] {port_name} 시리얼 통신 시작 (키보드 명령 송신 가능)...\n")
                except serial.SerialException:
                    time.sleep(0.1)
                    continue

            # 3. Read fast without blocking
            try:
                if ser.in_waiting > 0:
                    lines = ser.read(ser.in_waiting).decode('utf-8', errors='replace')
                    sys.stdout.write(lines)
                    sys.stdout.flush()
                else:
                    time.sleep(0.002) # 2ms loop
            except serial.SerialException:
                if ser and ser.is_open:
                    ser.close()
                time.sleep(0.1)

    except KeyboardInterrupt:
        print("\n[사용자 중단] 시리얼 모니터를 종료합니다.")
    finally:
        if ser and ser.is_open:
            ser.close()
            print("[종료] 시리얼 포트 닫힘.")

if __name__ == "__main__":
    main()
