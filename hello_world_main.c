/* idf_component_register(SRCS "hello_world_main.c" PRIV_REQUIRES spi_flash esp_wifi nvs_flash esp_timer driver INCLUDE_DIRS "") */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include <stdio.h>
#include <stdbool.h>
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "driver/touch_pad.h"
#include "esp_netif.h"
#include "esp_sntp.h"
#include <time.h>
#include "driver/gpio.h"

static const char *TAG = " ";
static const char *TAG_TIME = "TIME";

// ======================= CONFIGURAÇÃO =======================

#define WIFI_SSID "VIVOFIBRA-B1D8"
#define WIFI_PASS "3BE820A053"
#define TCP_PORT 5000
#define PC_IP "192.168.15.85"
#define PC_PORT 6050

//TCP 1 | UDP 0
#define USE_TCP 0


// ======================= WIFI =======================
static void wifi_init(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = { .sta = { .threshold.authmode = WIFI_AUTH_WPA2_PSK, }, };
    strcpy((char*)wifi_config.sta.ssid, WIFI_SSID);
    strcpy((char*)wifi_config.sta.password, WIFI_PASS);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "Conectando ao WiFi...");
    ESP_ERROR_CHECK(esp_wifi_connect());
}

// ======================= DEFINIÇÕES DE SISTEMA =======================
#define LED_PIN 2
#define TP_OBJ TOUCH_PAD_NUM7
#define TP_HMI TOUCH_PAD_NUM8
#define TP_ESTOP TOUCH_PAD_NUM9

#define ENC_T_MS 5
#define PRIO_ESTOP 5
#define PRIO_ENC 4
#define PRIO_CTRL 3
#define PRIO_SORT 2
#define PRIO_TIME 1
#define PRIO_MONITOR 1
#define STK 3072

#define DLINE_ENC_US (5000)
#define DLINE_CTRL_US (10000)
#define DLINE_SORT_US (10000)
#define DLINE_SAFE_US (5000)
#define DLINE_MONITOR (500000)
#define DLINE_TIME_US (1000000)

#define MK_K 10 
#define MK_M 8  

// ======================= HANDLES E IPC =======================
static TaskHandle_t hENC = NULL, hCTRL = NULL, hSORT = NULL, hSAFE = NULL, hMONITOR = NULL;
static TaskHandle_t hCtrlNotify = NULL;

static int ctrl_hist[MK_K] = {0}, sort_hist[MK_K] = {0}, monitor_hist[MK_K] = {0};
static int ctrl_index = 0, sort_index = 0, monitor_index = 0;
static int ctrl_count = 0, sort_count = 0, monitor_count = 0;

typedef struct { int64_t t_evt_us; } sort_evt_t;

static QueueHandle_t qSort = NULL;
static SemaphoreHandle_t semEStop = NULL;
static SemaphoreHandle_t semHMI = NULL;

typedef struct {
    float rpm;
    float pos_mm;
    float set_rpm;
} belt_state_t;

static belt_state_t g_belt = { .rpm = 0.f, .pos_mm = 0.f, .set_rpm = 120.0f };
static volatile uint32_t misses_enc = 0, misses_ctrl = 0, misses_sort = 0, misses_safe = 0;

//  VARIÁVEIS PARA WCRT/HWM
static int64_t max_duration_enc = 0, max_latency_enc = 0;
static int64_t max_duration_ctrl = 0, max_latency_ctrl = 0;
static int64_t max_duration_sort = 0, max_latency_sort = 0;
static int64_t max_duration_safe = 0, max_latency_safe = 0;
static int64_t max_duration_monitor = 0, max_latency_monitor = 0;
static int64_t max_duration_time = 0, max_latency_time = 0;

bool sort_active = false;
bool safety_active = false;
static uint32_t seq_counter = 0;

static inline void cpu_tight_loop_us(uint32_t us) {
    int64_t start = esp_timer_get_time();
    while ((esp_timer_get_time() - start) < us) {
        __asm__ __volatile__("nop");
    }
}
bool check_mk_firm(int *hist, int *index, int *count, bool on_time) {
    hist[*index] = on_time ? 1 : 0;
    *index = (*index + 1) % MK_K;
    if (*count < MK_K) (*count)++;

    int sum = 0;
    for (int i = 0; i < *count; i++) sum += hist[i];

    return (sum >= MK_M);
}


static void log_task(const char* task_name, int64_t t_evt, int64_t t_start, int64_t t_end,
                     uint32_t *misses, int64_t deadline_us,
                     int64_t *max_dur, int64_t *max_latency,
                     int *hist, int *index, int *count)
{
    int64_t latency = t_start - t_evt;
    int64_t dur = t_end - t_start;
    if (dur > *max_dur) *max_dur = dur;
    if (latency > *max_latency) *max_latency = latency;
    if (dur > deadline_us) (*misses)++;
    
    ESP_LOGI(TAG, "[%s] Evento=%lld | Início=%lld | Fim=%lld | Latência=%lld us | Duração=%lld us | Misses=%u | WCRT(MAX_DUR)=%lld | HWM(MAX_LAT)=%lld",
             task_name, (long long)t_evt, (long long)t_start, (long long)t_end,
             (long long)latency, (long long)dur, (unsigned)(*misses), (long long)*max_dur, (long long)*max_latency);

    bool on_time = (dur <= deadline_us);
    if (hist != NULL) {  // só verifica MK se a tarefa tiver história
        bool firm_ok = check_mk_firm(hist, index, count, on_time);
        if (!firm_ok) {
            ESP_LOGW(TAG, "[%s] VIOLAÇÃO (m,k)-firm detectada!", task_name);
        }
    }
}


// ======================= TAREFAS =======================
static void task_enc_sense(void *arg) {
    TickType_t next = xTaskGetTickCount();
    TickType_t T = pdMS_TO_TICKS(ENC_T_MS);
    if (T == 0) T = 1;

    for (;;) {
        // Atualiza RPM e posição simulada da esteira
        float err = g_belt.set_rpm - g_belt.rpm;
        g_belt.rpm += 0.05f * err;
        g_belt.pos_mm += (g_belt.rpm / 60.0f) * (ENC_T_MS / 1000.0f) * 100.0f;
        if (g_belt.rpm < 0) g_belt.rpm = 0;
        if (g_belt.rpm > 200) g_belt.rpm = 200;
        cpu_tight_loop_us(900);

        if (hCtrlNotify) xTaskNotifyGive(hCtrlNotify);
        vTaskDelayUntil(&next, T);
    }
}

// Controle de velocidade
static void task_spd_ctrl(void *arg) {
    float kp = 0.4f, ki = 0.1f, integ = 0.f;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t t_evt = esp_timer_get_time();
        int64_t t_start = esp_timer_get_time();
        float err = g_belt.set_rpm - g_belt.rpm;
        integ += err * (ENC_T_MS / 1000.0f);
        float u = kp * err + ki * integ;
        g_belt.set_rpm += 0.1f * u;
        if (g_belt.set_rpm < 0) g_belt.set_rpm = 0;
        if (g_belt.set_rpm > 200) g_belt.set_rpm = 200;
        cpu_tight_loop_us(1200);

        if (xSemaphoreTake(semHMI, 0) == pdTRUE) {
            int64_t t_end = esp_timer_get_time();
            printf("HMI -> Velocidade: %.1f RPM | Setpoint: %.1f RPM | Posição: %.1f mm\n",
                   g_belt.rpm, g_belt.set_rpm, g_belt.pos_mm);
            cpu_tight_loop_us(800);
            log_task("CTRL", t_evt, t_start, t_end, &misses_ctrl, DLINE_CTRL_US, &max_duration_ctrl, &max_latency_ctrl, ctrl_hist, &ctrl_index, &ctrl_count);
        }
    }
}

static void task_sort_act(void *arg) {
    sort_evt_t ev;
    for (;;) {
        if (xQueueReceive(qSort, &ev, portMAX_DELAY) == pdTRUE) {
            sort_active = true;
            int64_t t_start = esp_timer_get_time();
            cpu_tight_loop_us(1000);
            int64_t t_end = esp_timer_get_time();
            log_task("SORT", ev.t_evt_us, t_start, t_end, &misses_sort, DLINE_SORT_US, &max_duration_sort, &max_latency_sort, sort_hist, &sort_index, &sort_count);
            sort_active = false;
        }
    }
}

static void task_safety(void *arg) {
    for (;;) {
        if (xSemaphoreTake(semEStop, portMAX_DELAY) == pdTRUE) {
            safety_active = true;
            int64_t t_evt = esp_timer_get_time();
            int64_t t_start = esp_timer_get_time();
            g_belt.set_rpm = 0.f;
            cpu_tight_loop_us(1000);
            int64_t t_end = esp_timer_get_time();
            log_task("SAFETY", t_evt, t_start, t_end, &misses_safe, DLINE_SAFE_US, &max_duration_safe, &max_latency_safe, NULL, NULL, NULL);
            safety_active = false;
        }
    }
}

// ======================= TOUCH =======================
void IRAM_ATTR touch_isr_handler(void* arg) {
    uint32_t pad_intr = touch_pad_get_status();
    touch_pad_clear_status();
    int64_t now = esp_timer_get_time();
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // Detecta toque e sinaliza tarefas correspondentes
    if (pad_intr & BIT(TP_OBJ)) {
        sort_evt_t ev = { .t_evt_us = now };
        xQueueSendFromISR(qSort, &ev, &xHigherPriorityTaskWoken);
    }
    if (pad_intr & BIT(TP_HMI)) xSemaphoreGiveFromISR(semHMI, &xHigherPriorityTaskWoken);
    if (pad_intr & BIT(TP_ESTOP)) xSemaphoreGiveFromISR(semEStop, &xHigherPriorityTaskWoken);

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void touch_init() {
    touch_pad_init();
    touch_pad_set_fsm_mode(TOUCH_FSM_MODE_TIMER);
    touch_pad_set_voltage(TOUCH_HVOLT_2V7, TOUCH_LVOLT_0V5, TOUCH_HVOLT_ATTEN_1V);
    touch_pad_config(TP_OBJ, 0);
    touch_pad_config(TP_HMI, 0);
    touch_pad_config(TP_ESTOP, 0);
    uint16_t val;
    touch_pad_read(TP_OBJ, &val); touch_pad_set_thresh(TP_OBJ, val * 2 / 3);
    touch_pad_read(TP_HMI, &val); touch_pad_set_thresh(TP_HMI, val * 2 / 3);
    touch_pad_read(TP_ESTOP, &val); touch_pad_set_thresh(TP_ESTOP, val * 2 / 3);
    touch_pad_isr_register(touch_isr_handler, NULL);
    touch_pad_intr_enable();
    touch_pad_sw_start();
}

static void led_init(void) {
    gpio_reset_pin(LED_PIN);
    gpio_set_direction(LED_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(LED_PIN, 0); // LED desligado por padrão
}

// ======================= MONITOR TASK =======================

static void monitor_task(void *arg) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    int client_sock = -1; 
    int sock_udp = -1; 

#if USE_TCP 
    int sock_tcp = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    struct sockaddr_in addr = {0};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(TCP_PORT);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind(sock_tcp, (struct sockaddr*)&addr, sizeof(addr));
    listen(sock_tcp, 1);
    ESP_LOGI("MONITOR", "TCP ativo. Aguardando conexões...");

    struct sockaddr_in6 source_addr_tcp;
    socklen_t addr_len_tcp = sizeof(source_addr_tcp);
    client_sock = accept(sock_tcp, (struct sockaddr *)&source_addr_tcp, &addr_len_tcp);
    if (client_sock < 0) {
        ESP_LOGE("MONITOR", "Falha ao aceitar conexão TCP");
        close(sock_tcp);
        vTaskDelete(NULL);
    }
    ESP_LOGI("MONITOR", "Cliente conectado via TCP");
#else
    // UDP COMANDOS DO PC
    sock_udp = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    
    // //Espera pacotes enviados pelo PC
    struct sockaddr_in udp_local_addr = {0};
    udp_local_addr.sin_family = AF_INET;
    udp_local_addr.sin_port = htons(PC_PORT); 
    udp_local_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind(sock_udp, (struct sockaddr*)&udp_local_addr, sizeof(udp_local_addr));
    ESP_LOGI("MONITOR", "UDP ativo. ESCUTANDO comandos na porta %d", PC_PORT);

    // Gera dados para enviar ao Servidor UDP
    struct sockaddr_in udp_dest = {0};
    udp_dest.sin_family = AF_INET;
    udp_dest.sin_port = htons(PC_PORT);
    inet_pton(AF_INET, PC_IP, &udp_dest.sin_addr);
    ESP_LOGI("MONITOR", "ENVIANDO logs para %s:%d", PC_IP, PC_PORT);
#endif

    uint32_t misses_monitor = 0;
    char rx[256];

    while (1) {
        int64_t t_evt = esp_timer_get_time();
        int64_t t_start = esp_timer_get_time();

        int len = 0;
        
#if USE_TCP
        
        len = recv(client_sock, rx, sizeof(rx)-1, MSG_DONTWAIT);
#else
        // RECEBER COMANDOS UDP
        struct timeval tv = { .tv_sec = 0, .tv_usec = 10000 }; // Timeout curto (10ms)
        setsockopt(sock_udp, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        struct sockaddr_in source_addr_udp;
        socklen_t addr_len_udp = sizeof(source_addr_udp);
        len = recvfrom(sock_udp, rx, sizeof(rx) - 1, 0,
                           (struct sockaddr *)&source_addr_udp, &addr_len_udp);
#endif 

        if (len > 0) {
            rx[len] = 0;
            ESP_LOGI("MONITOR", "Comando recebido: %s", rx);

            if (strstr(rx, "start sort")) {
                if (!sort_active) {
                    xTaskCreatePinnedToCore(task_sort_act, "sort_act", 4096, NULL, PRIO_SORT, &hSORT, 0);
                    sort_active = true;
                    ESP_LOGI("MONITOR", "Task SORT ativada via comando.");
                }
            } else if (strstr(rx, "stop sort")) {
                if (sort_active) {
                    vTaskDelete(hSORT);
                    sort_active = false;
                    hSORT = NULL;
                    ESP_LOGI("MONITOR", "Task SORT desativada via comando.");
                }
            } else if (strstr(rx, "start safety")) {
                if (!safety_active) {
                    xTaskCreatePinnedToCore(task_safety, "task_safety", 4096, NULL, PRIO_ESTOP, &hSAFE, 0);
                    safety_active = true;
                    gpio_set_level(LED_PIN, 1);
                    ESP_LOGI("MONITOR", "Task SAFETY ativada via comando. LED ON.");
                }
            } else if (strstr(rx, "stop safety")) {
                if (safety_active) {
                    vTaskDelete(hSAFE);
                    safety_active = false;
                    gpio_set_level(LED_PIN, 0);
                    hSAFE = NULL;
                    ESP_LOGI("MONITOR", "Task SAFETY desativada via comando. LED OFF.");
                }
            }
        }
        
        //ENVIAR LOG
        struct timeval now;
        gettimeofday(&now, NULL);
        seq_counter++;

        char log_msg[200];
        int sent_bytes = 0;

#if USE_TCP
        // Lógica de envio TCP
        snprintf(log_msg, sizeof(log_msg),
            "{\"seq\":%lu,\"proto\":\"TCP\",\"sort\":%d,\"safety\":%d,\"ts_sntp\":\"%ld.%06ld\"}",
            seq_counter, sort_active, safety_active, (long)now.tv_sec, (long)now.tv_usec);

        sent_bytes = send(client_sock, log_msg, strlen(log_msg), 0);
        
        if (sent_bytes < 0) {
            ESP_LOGE("LOG_SEND", "Erro no envio (TCP)");
        } else {
            ESP_LOGI("LOG_SEND", "Enviado (TCP): %s", log_msg);
        }
#else
        // Lógica de envio UDP (Com formato JSON ts_sntp de alta resolução)
        snprintf(log_msg, sizeof(log_msg),
            "{\"seq\":%lu,\"proto\":\"UDP\",\"sort\":%d,\"safety\":%d,\"ts_sntp\":\"%ld.%06ld\"}",
            seq_counter, sort_active, safety_active, (long)now.tv_sec, (long)now.tv_usec);
        
        sent_bytes = sendto(sock_udp, log_msg, strlen(log_msg), 0,
                             (struct sockaddr*)&udp_dest, sizeof(udp_dest));
        ESP_LOGI("UDP_LOG", "Enviado (UDP): %s", log_msg);
#endif

        int64_t t_end = esp_timer_get_time();
        log_task("MONITOR", t_evt, t_start, t_end, &misses_monitor, DLINE_MONITOR, &max_duration_monitor, &max_latency_monitor, monitor_hist, &monitor_index, &monitor_count);
        
        // Delay de 1000ms (1s)
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1000));
    }
    
// Fechamento dos sockets
#if USE_TCP
    if (client_sock >= 0) close(client_sock);
    close(sock_tcp);
#else
    close(sock_udp);
#endif
    vTaskDelete(NULL);
}

// ======================= TIME TASK =======================
static void time_sync_notification_cb(struct timeval *tv) {
    ESP_LOGI(TAG_TIME, "Hora sincronizada via SNTP!");
}

static void time_task(void *arg) {
    setenv("TZ", "GMT+3", 1);
    tzset();
    esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "a.st1.ntp.br");
    esp_sntp_setservername(1, "b.st1.ntp.br");
    esp_sntp_setservername(2, "pool.ntp.org");
    esp_sntp_set_time_sync_notification_cb(time_sync_notification_cb);
    esp_sntp_init();

    for (int i = 0; i < 30 && esp_sntp_get_sync_status() == SNTP_SYNC_STATUS_RESET; ++i)
        vTaskDelay(pdMS_TO_TICKS(500));

    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint32_t misses_time = 0;

    while (1) {
        int64_t t_evt = esp_timer_get_time();
        int64_t t_start = esp_timer_get_time();
        time_t now;
        time(&now);
        struct tm timeinfo;
        localtime_r(&now, &timeinfo);
        ESP_LOGI(TAG_TIME, "Hora atual: %02d:%02d:%02d",
                 timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
        int64_t t_end = esp_timer_get_time();
        log_task("TIME", t_evt, t_start, t_end, &misses_time, DLINE_TIME_US, &max_duration_time, &max_latency_time, NULL, NULL, NULL);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1000));
    }
}

// ======================= MAIN =======================
void app_main(void) {
    ESP_ERROR_CHECK(nvs_flash_init());
    wifi_init();
    ESP_LOGI(TAG, "=== Sistema Esteira Industrial iniciado ===");
    vTaskDelay(pdMS_TO_TICKS(5000));
    semEStop = xSemaphoreCreateBinary();
    semHMI = xSemaphoreCreateBinary();
    qSort = xQueueCreate(10, sizeof(sort_evt_t));
    touch_init();
    led_init();

    xTaskCreatePinnedToCore(task_safety, "SAFETY", STK, NULL, PRIO_ESTOP, &hSAFE, 0);
    xTaskCreatePinnedToCore(task_enc_sense,"ENC_SENSE",STK, NULL, PRIO_ENC, &hENC, 0);
    xTaskCreatePinnedToCore(task_spd_ctrl, "SPD_CTRL", STK, NULL, PRIO_CTRL, &hCTRL, 0);
    hCtrlNotify = hCTRL;
    xTaskCreatePinnedToCore(task_sort_act, "SORT_ACT", STK, NULL, PRIO_SORT, &hSORT, 0);
    xTaskCreate(monitor_task, "MONITOR", 8192, NULL, PRIO_MONITOR, &hMONITOR);
    xTaskCreate(time_task, "TIME_TASK", 4096, NULL, PRIO_TIME, NULL);
}