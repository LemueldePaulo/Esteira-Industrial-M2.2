import socket
import threading
import json
import time

# ======================= CONFIGURAÇÃO =======================
ESP_IP = "192.168.15.63"  # IP da ESP32
PORT = 5000               # Porta TCP

# ======================= RECEPÇÃO DE LOGS =======================
def receive_logs(s):
    print("Iniciando monitoramento de logs TCP...")
    while True:
        try:
            data = s.recv(1024)  # Recebe até 1KB de dados
            if not data:
                print("Conexão perdida com a ESP32.")
                break

            # Tratamento de pacotes JSON concatenados
            messages = data.decode('utf-8').strip().split('}{')
            for i, msg_part in enumerate(messages):
                if i > 0:
                    msg_part = '{' + msg_part
                if i < len(messages) - 1:
                    msg_part = msg_part + '}'

                log_data = json.loads(msg_part)
                ts = float(log_data["ts_sntp"])
                delay_ms = (time.time() - ts) * 1000  # Calcula latência aproximada

                print(f"\n[LOG] Seq={log_data['seq']} | Sort={log_data['sort']} | Safe={log_data['safety']} | TS={log_data['ts_sntp']} | Latencia={delay_ms:.3f} ms")
                
        except json.JSONDecodeError as e:
            print(f"[RECV ERROR] JSON inválido: {e}. Dados recebidos: {data.decode('utf-8')}")
        except Exception as e:
            print(f"[RECV ERROR] Erro de recepção: {e}")
            break

# ======================= LÓGICA PRINCIPAL =======================
if __name__ == "__main__":
    try:
        s = socket.create_connection((ESP_IP, PORT))  # Conecta à ESP32
        print("Conectado à ESP32.")

        # Thread para monitoramento de logs
        recv_thread = threading.Thread(target=receive_logs, args=(s,))
        recv_thread.daemon = True
        recv_thread.start()

        # Loop de envio de comandos
        print("Digite comandos (sair - start sort - stop sort - start safety - stop safety ):")
        while recv_thread.is_alive():
            msg = input("> ")
            if msg.lower() == "sair":
                break
            s.sendall((msg + "\n").encode())  # Envia comando para ESP32
            print("Comando Enviado:", msg)

    except ConnectionRefusedError:
        print(f"Erro: Conexão recusada. Verifique o IP e a monitor_task.")
    except TimeoutError:
        print("Erro: Tempo limite esgotado.")
    except Exception as e:
        print(f"Erro inesperado: {e}")
    finally:
        if 's' in locals() and s:
            s.close()
        print("Cliente encerrado.")
