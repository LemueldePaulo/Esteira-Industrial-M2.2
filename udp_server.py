import socket
import json
import time
import threading
import sys

# ======================= CONFIGURAÇÃO =======================
ESP_IP = "192.168.15.63"  # IP da ESP32 na rede
UDP_IP = "0.0.0.0"        # Escuta em todos os IPs do PC
UDP_PORT = 6050            # Porta usada pelo PC para logs e comandos
PROMPT = "Comando > "
EXIT_FLAG = threading.Event()

# ======================= Socket UDP global =======================
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))
print(f"Aguardando Logs UDP em {UDP_IP}:{UDP_PORT}. Enviando comandos para {ESP_IP}:{UDP_PORT}")

# ======================= THREAD DE INPUT =======================
def command_input_thread():
    """Thread dedicada a capturar comandos do teclado e enviá-los à ESP32."""
    while not EXIT_FLAG.is_set():
        try:
            command = input(PROMPT).strip()
            if command.lower() == "sair":
                print("\nEncerrando cliente.")
                EXIT_FLAG.set()
                # Envia dado vazio para desbloquear recvfrom
                sock.sendto(b'', (UDP_IP, UDP_PORT))
                break
            if command:
                sock.sendto((command + "\n").encode(), (ESP_IP, UDP_PORT))
                sys.stdout.write('\r' + ' ' * 80 + '\r')
                print(f"Comando UDP Enviado: {command}")
                sys.stdout.write(PROMPT)
                sys.stdout.flush()
        except EOFError:
            print("\nEncerrando devido a EOF.")
            EXIT_FLAG.set()
            break
        except Exception as e:
            if not EXIT_FLAG.is_set():
                print(f"[INPUT ERROR] {e}")
            break

# ======================= THREAD DE RECEBIMENTO =======================
def log_receiver_thread():
    """Thread principal dedicada a receber logs da ESP32."""
    sock.settimeout(0.5)  # Timeout para checar EXIT_FLAG periodicamente
    while not EXIT_FLAG.is_set():
        try:
            data, addr = sock.recvfrom(1024)
            if not data:
                continue

            msg = data.decode('utf-8')

            try:
                log_data = json.loads(msg)
                ts = float(log_data['ts_sntp'])
                delay_ms = (time.time() - ts) * 1000  # latência em ms

                # Limpa o prompt e imprime o log
                sys.stdout.write('\r' + ' ' * 80 + '\r')
                print(f"[LOG] De {addr[0]}: Seq={log_data['seq']} | "
                      f"Sort={log_data['sort']} | Safe={log_data['safety']} | "
                      f"TS={log_data['ts_sntp']} | Latência={delay_ms:.3f} ms")
                sys.stdout.write(PROMPT)
                sys.stdout.flush()
            except json.JSONDecodeError:
                sys.stdout.write('\r' + ' ' * 80 + '\r')
                print(f"[RECV ERROR] JSON Inválido: {msg[:50]}...")
                sys.stdout.write(PROMPT)
                sys.stdout.flush()

        except socket.timeout:
            continue
        except Exception as e:
            if not EXIT_FLAG.is_set():
                print(f"[RECV ERROR] Erro inesperado: {e}")
                EXIT_FLAG.set()
            break

# ======================= MAIN =======================
if __name__ == "__main__":
    try:
        # Thread para entrada de comandos
        input_thread = threading.Thread(target=command_input_thread)
        input_thread.daemon = True
        input_thread.start()

        # Thread principal para recebimento de logs
        log_receiver_thread()

    finally:
        EXIT_FLAG.set()
        if 'input_thread' in locals() and input_thread.is_alive():
            input_thread.join(timeout=1)
        sock.close()
        print("Cliente encerrado.")