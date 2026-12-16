#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include "web_ui.h" // [WEB] Giao dien tren dien thoai

//r ============================================================================
//r 1. [WEB] CẤU HÌNH WIFI
//r ============================================================================
const char* WIFI_SSID = "P513A";
const char* WIFI_PASS = "aenhombip";

const char* AP_SSID   = "XeDoLine_PID";
const char* AP_PASS   = "12345678";

//r ============================================================================
//r 2. PIN
//r ============================================================================
//g SENSOR LINE PIN (Tu trai sang phai D1..D8: D1=25 & D8=26 la Digital; D2..D7 la Analog)
const uint8_t sensor_line_PIN[8] = {25, 39, 36, 34, 35, 32, 33, 26};
const bool    sensor_is_adc1[8]  = {false, true, true, true, true, true, true, false};

int16_t sensor_distance[8] = {-2800, -2000, -1200, -400, 400, 1200, 2000, 2800};
int16_t valS_max[8] = {4095, 0, 0, 0, 0, 0, 0, 4095};
int16_t valS_min[8] = {0, 4095, 4095, 4095, 4095, 4095, 4095, 0};
int32_t valS_ChuanHoa[8];

//g ĐC A PIN
const uint8_t AIN1_PIN = 16;
const uint8_t AIN2_PIN = 17;
const uint8_t PWA_PIN  = 5;

//g ĐC B PIN
const uint8_t BIN1_PIN = 22;
const uint8_t BIN2_PIN = 21;
const uint8_t PWB_PIN  = 19;

const uint8_t STBY     = 18; //w on/off driver

//w speed
volatile int16_t min_speed  = -100;
volatile int16_t max_speed  = 240;
volatile int16_t base_speed = 200;

//g PID (nhan 1000 lan)
volatile int16_t Kp = 180;
volatile int16_t Kd = 0;
volatile int16_t Ki = 0;

volatile bool is_running  = false;
volatile int16_t error    = 0;
int16_t last_error        = 0;
uint32_t last_print       = 0;

//w Bien dem vach start/stop
volatile uint8_t so_vach  = 0;
bool dang_de_vach         = false;

// [WEB] Bien phuc vu hien thi va dieu khien tren dien thoai
volatile bool is_calibrating   = false;
volatile bool enable_dem_vach  = false;
volatile bool req_calibrate    = false;
volatile bool req_quay_180     = false;
volatile int16_t cur_spd_L     = 0;
volatile int16_t cur_spd_R     = 0;
volatile uint8_t sensor_bits   = 0;
volatile uint64_t err_abs_sum  = 0;
volatile uint32_t err_samples  = 0;

Preferences prefs;      // [WEB] Luu thong so vao Flash
WebServer   server(80); // [WEB] Web server cong 80

void set_speed_motor(int16_t speed_left, int16_t speed_right);
void quay_dau_180();

//r ============================================================================
//r 3. [WEB] LUU / TAI THONG SO TU FLASH
//r ============================================================================
void load_settings() {
    prefs.begin("linecar", true);
    Kp         = prefs.getShort("kp", 180);
    Kd         = prefs.getShort("kd", 0);
    Ki         = prefs.getShort("ki", 0);
    base_speed = prefs.getShort("base", 200);
    max_speed  = prefs.getShort("max", 240);
    for (int i = 1; i <= 6; i++) {
        char k1[8], k2[8];
        sprintf(k1, "mn%d", i); sprintf(k2, "mx%d", i);
        valS_min[i] = prefs.getShort(k1, 4095);
        valS_max[i] = prefs.getShort(k2, 0);
    }
    prefs.end();
}

void save_settings() {
    prefs.begin("linecar", false);
    prefs.putShort("kp", Kp);
    prefs.putShort("kd", Kd);
    prefs.putShort("ki", Ki);
    prefs.putShort("base", base_speed);
    prefs.putShort("max", max_speed);
    for (int i = 1; i <= 6; i++) {\
        char k1[8], k2[8];
        sprintf(k1, "mn%d", i); sprintf(k2, "mx%d", i);
        prefs.putShort(k1, valS_min[i]);
        prefs.putShort(k2, valS_max[i]);
    }
    prefs.end();
}

//r ============================================================================
//r 4. MOTOR 
//r ============================================================================
void motor_init() {
    pinMode(AIN1_PIN, OUTPUT);
    pinMode(AIN2_PIN, OUTPUT);
    pinMode(PWA_PIN, OUTPUT);
    pinMode(BIN1_PIN, OUTPUT);
    pinMode(BIN2_PIN, OUTPUT);
    pinMode(PWB_PIN, OUTPUT);
    pinMode(STBY, OUTPUT);

    digitalWrite(STBY, HIGH);

    ledcSetup(0, 20000, 8);
    ledcAttachPin(PWA_PIN, 0);
    ledcSetup(1, 20000, 8);
    ledcAttachPin(PWB_PIN, 1);
}

void set_speed_motor(int16_t speed_left, int16_t speed_right) {
    if (speed_left > max_speed) speed_left = max_speed;
    if (speed_left < min_speed) speed_left = min_speed;
    if (speed_right > max_speed) speed_right = max_speed;
    if (speed_right < min_speed) speed_right = min_speed;

    cur_spd_L = speed_left;  // [WEB] Gui toc do len web
    cur_spd_R = speed_right;

    //w trái
    if (speed_left > 0) {
        digitalWrite(AIN1_PIN, HIGH);
        digitalWrite(AIN2_PIN, LOW);
        ledcWrite(0, speed_left);
    } else if (speed_left < 0) {
        digitalWrite(AIN1_PIN, LOW);
        digitalWrite(AIN2_PIN, HIGH);
        ledcWrite(0, -speed_left);
    } else {
        digitalWrite(AIN1_PIN, LOW);
        digitalWrite(AIN2_PIN, LOW);
        ledcWrite(0, 0);
    }

    //w phải
    if (speed_right > 0) {
        digitalWrite(BIN1_PIN, HIGH);
        digitalWrite(BIN2_PIN, LOW);
        ledcWrite(1, speed_right);
    } else if (speed_right < 0) {
        digitalWrite(BIN1_PIN, LOW);
        digitalWrite(BIN2_PIN, HIGH);
        ledcWrite(1, -speed_right);
    } else {
        digitalWrite(BIN1_PIN, LOW);
        digitalWrite(BIN2_PIN, LOW);
        ledcWrite(1, 0);
    }
}

//r ============================================================================
//r 5. QUÉT - CHUẨN HÓA
//r ============================================================================
int16_t doc_1_mat(uint8_t i) {
    if (sensor_is_adc1[i]) {
        return analogRead(sensor_line_PIN[i]);
    } else {
        return digitalRead(sensor_line_PIN[i]) ? 4095 : 0;
    }
}

void FUN_SENSOR_LINE() {
    is_calibrating = true; // [WEB]
    is_running = false;
    uint32_t start_time = millis();
    uint32_t last_cal_print = 0;

    for (int8_t i = 1; i <= 6; i++) {
        valS_min[i] = 4095;
        valS_max[i] = 0;
    }
    valS_min[0] = 0; valS_max[0] = 4095;
    valS_min[7] = 0; valS_max[7] = 4095;

    Serial.println("START QUÉT MIN/MAX TRONG 2s (D1 -> D8)");
    int16_t start_speed = 95;

    while (millis() - start_time < 2000) {
        uint32_t haft_time = millis() - start_time;

        if (haft_time < 500) {
            set_speed_motor(start_speed, start_speed);
        } else if (haft_time < 1500) {
            set_speed_motor(-start_speed, -start_speed);
        } else {
            set_speed_motor(start_speed, start_speed);
        }

        for (int8_t i = 0; i < 8; i++) {
            int16_t val = doc_1_mat(i);
            if (sensor_is_adc1[i]) {
                if (val <= valS_min[i]) valS_min[i] = val;
                if (val >= valS_max[i]) valS_max[i] = val;
            }
            int16_t clamped = constrain(val, valS_min[i], valS_max[i]);
            if (valS_max[i] > valS_min[i]) {
                valS_ChuanHoa[i] = map(clamped, valS_min[i], valS_max[i], 0, 1000);
            } else {
                valS_ChuanHoa[i] = 0;
            }
        }

        if (millis() - last_cal_print >= 400) {
            last_cal_print = millis();
            Serial.print("Min[D1..D8]: ");
            for (int8_t i = 0; i < 8; i++) Serial.printf("%4d ", valS_min[i]);
            Serial.print("| Max[D1..D8]: ");
            for (int8_t i = 0; i < 8; i++) Serial.printf("%4d ", valS_max[i]);
            Serial.println();
        }
        delay(5);
    }
    set_speed_motor(0, 0);
    save_settings();        // [WEB] Luu vao Flash
    is_calibrating = false; // [WEB]

    Serial.println("\n>>> HOAN TAT 2 GIAY! Bang gia tri chot:");
    Serial.print("MIN (Trang) [D1..D8]: ");
    for (int8_t i = 0; i < 8; i++) Serial.printf("%4d ", valS_min[i]);
    Serial.println();
    Serial.print("MAX (Den)   [D1..D8]: ");
    for (int8_t i = 0; i < 8; i++) Serial.printf("%4d ", valS_max[i]);
    Serial.println("\n--------------------------------------------------");
}

int16_t ChuanHoa_trongTam() {
    uint8_t bits = 0; // [WEB]

    for (int8_t i = 0; i <= 7; i++) {
        int16_t val = doc_1_mat(i);
        val = constrain(val, valS_min[i], valS_max[i]);
        if (valS_max[i] > valS_min[i]) {
            valS_ChuanHoa[i] = map(val, valS_min[i], valS_max[i], 0, 1000);
        } else {
            valS_ChuanHoa[i] = 0;
        }
        if (valS_ChuanHoa[i] > 450) bits |= (1 << i); // [WEB]
    }
    sensor_bits = bits; // [WEB]

    int32_t sum_ChuanHoa_MAU = 0;
    int32_t sum_ChuanHoa_TU  = 0;
    for (int8_t i = 0; i <= 7; i++) {
        sum_ChuanHoa_MAU += valS_ChuanHoa[i];
        sum_ChuanHoa_TU  += valS_ChuanHoa[i] * sensor_distance[i];
    }

    if (sum_ChuanHoa_MAU > 200) {
        error = sum_ChuanHoa_TU / sum_ChuanHoa_MAU;
        return error;
    } else {
        error = last_error;
        return error;
    }
}

void PID() {
    static int32_t sum_error = 0;
    sum_error += error;
    sum_error = constrain(sum_error, -5000, 5000);
    if (abs(error) < 50) sum_error = 0;

    int32_t pid = (Kp * error + Kd * (error - last_error) + Ki * sum_error) / 1000;
    last_error = error;

    int16_t spd_L = base_speed - pid;
    int16_t spd_R = base_speed + pid;
    set_speed_motor(spd_L, spd_R);

    err_abs_sum += abs(error); // [WEB]
    err_samples++;             // [WEB]

    if (millis() - last_print >= 250) {
        last_print = millis();
        Serial.print("Norm[D1..D8]: ");
        for (int8_t i = 0; i < 8; i++) Serial.printf("%4ld ", valS_ChuanHoa[i]);
        Serial.printf("| Err:%5d | L:%4d R:%4d\n", error, spd_L, spd_R);
    }
}

//r ============================================================================
//r 6. QUAY ĐẦU 180 ĐỘ AND CHECK VẠCH
//r ============================================================================
void quay_dau_180() {
    int16_t toc_do_xoay = 130;

    set_speed_motor(toc_do_xoay, -toc_do_xoay);
    delay(450);

    uint32_t bat_dau_do = millis();
    while (millis() - bat_dau_do < 1000) {
        int16_t mat_giua_1 = map(constrain(doc_1_mat(3), valS_min[3], valS_max[3]), valS_min[3], valS_max[3], 0, 1000);
        int16_t mat_giua_2 = map(constrain(doc_1_mat(4), valS_min[4], valS_max[4]), valS_min[4], valS_max[4], 0, 1000);
        if (mat_giua_1 > 700 || mat_giua_2 > 700) break;
        delay(2);
    }

    set_speed_motor(-80, 80);
    delay(25);
    set_speed_motor(0, 0);

    last_error = 0;
    dang_de_vach = false;
}

void kiem_tra_vach() {
    uint8_t so_mat_den = 0;
    for (int8_t i = 0; i < 8; i++) {
        if (valS_ChuanHoa[i] > 750) so_mat_den++;
    }

    if (so_mat_den >= 6) {
        if (dang_de_vach == false) {
            dang_de_vach = true;
            so_vach++;
            if (so_vach == 2) {
                quay_dau_180();
            } else if (so_vach == 3) {
                is_running = false;
                set_speed_motor(0, 0);
            }
        }
    } else if (so_mat_den <= 3) {
        dang_de_vach = false;
    }
}

//r ============================================================================
//r 7. [WEB] WEB SERVER CHAY TREN CORE 0
//r ============================================================================
void setup_web_routes() {
    server.on("/", HTTP_GET, []() {
        server.send_P(200, "text/html", WEB_UI_HTML);
    });

    server.on("/status", HTTP_GET, []() {
        uint32_t avg = (err_samples > 0) ? (err_abs_sum / err_samples) : 0;
        char json[260];
        snprintf(json, sizeof(json),
            "{\"run\":%s,\"cal\":%s,\"err\":%d,\"pl\":%d,\"pr\":%d,\"avg\":%lu,\"bits\":%u,\"kp\":%d,\"kd\":%d,\"ki\":%d,\"base\":%d,\"max\":%d,\"vach\":%u,\"evach\":%s}",
            is_running ? "true" : "false",
            is_calibrating ? "true" : "false",
            error, cur_spd_L, cur_spd_R, (unsigned long)avg, sensor_bits,
            Kp, Kd, Ki, base_speed, max_speed, so_vach,
            enable_dem_vach ? "true" : "false"
        );
        server.send(200, "application/json", json);
    });

    server.on("/set", HTTP_GET, []() {
        if (server.hasArg("kp"))   Kp         = server.arg("kp").toInt();
        if (server.hasArg("kd"))   Kd         = server.arg("kd").toInt();
        if (server.hasArg("ki"))   Ki         = server.arg("ki").toInt();
        if (server.hasArg("base")) base_speed = server.arg("base").toInt();
        if (server.hasArg("max"))  max_speed  = server.arg("max").toInt();
        server.send(200, "text/plain", "OK");
    });

    server.on("/cmd", HTTP_GET, []() {
        String a = server.arg("a");
        if (a == "start") {
            last_error = 0; err_abs_sum = 0; err_samples = 0;
            so_vach = 1; dang_de_vach = true;
            is_running = true;
        } else if (a == "stop") {
            is_running = false;
            set_speed_motor(0, 0);
        } else if (a == "cal") {
            req_calibrate = true;
        } else if (a == "save") {
            save_settings();
        } else if (a == "reset_err") {
            err_abs_sum = 0; err_samples = 0; so_vach = 0; dang_de_vach = false;
        } else if (a == "toggle_vach") {
            enable_dem_vach = !enable_dem_vach;
        } else if (a == "quay180") {
            req_quay_180 = true;
        }
        server.send(200, "text/plain", "OK");
    });

    server.begin();
}

void wifiTask(void* param) {
    bool try_sta = (String(WIFI_SSID) != "TEN_WIFI_PHONG" && strlen(WIFI_SSID) > 0);
    if (try_sta) {
        WiFi.mode(WIFI_STA);
        WiFi.begin(WIFI_SSID, WIFI_PASS);
        Serial.printf("\nDang ket noi WiFi phong [%s]...", WIFI_SSID);
        uint32_t t0 = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - t0 < 6000) {
            delay(250);
            Serial.print(".");
        }
    }

    if (WiFi.status() == WL_CONNECTED) {
        MDNS.begin("xedoline");
        Serial.println("\n>>> WIFI PHONG OK! Mo trinh duyet vao: http://xedoline.local");
        Serial.println(">>> Hoac IP: http://" + WiFi.localIP().toString());
    } else {
        WiFi.mode(WIFI_AP);
        WiFi.softAP(AP_SSID, AP_PASS);
        Serial.printf("\n>>> TU PHAT WIFI: %s | Pass: %s\n", AP_SSID, AP_PASS);
        Serial.println(">>> Mo trinh duyet vao: http://192.168.4.1");
    }

    setup_web_routes();
    for (;;) {
        server.handleClient();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

//r ============================================================================
//r 8. SETUP - LOOP
//r ============================================================================
void setup() {
    Serial.begin(115200);
    analogReadResolution(12);
    for (int i = 0; i < 8; i++) pinMode(sensor_line_PIN[i], INPUT);

    load_settings(); //w [WEB]
    motor_init();
    set_speed_motor(0, 0);

    xTaskCreatePinnedToCore(wifiTask, "WiFiWebTask", 6144, NULL, 1, NULL, 0); // [WEB]
    Serial.println("San sang! Mo Web tren dien thoai hoac go 'c' de chay, 's' de dung.");
}

void loop() {
    if (req_calibrate) { // [WEB]
        req_calibrate = false;
        FUN_SENSOR_LINE();
        return;
    }
    if (req_quay_180) { // [WEB]
        req_quay_180 = false;
        bool was_run = is_running;
        is_running = false;
        quay_dau_180();
        is_running = was_run;
        return;
    }

    if (Serial.available() > 0) {
        char cmd = Serial.read();
        if (cmd == 'c' || cmd == 'C') {
            Serial.println(">>> BAT DAU CHAY!");
            last_error = 0; err_abs_sum = 0; err_samples = 0;
            so_vach = 1; dang_de_vach = true;
            is_running = true;
        } else if (cmd == 's' || cmd == 'S') {
            Serial.println(">>> DUNG!");
            is_running = false;
            set_speed_motor(0, 0);
        }
    }

    ChuanHoa_trongTam();

    if (is_running) {
        if (enable_dem_vach) kiem_tra_vach();
        if (is_running) {
            PID();
        }
    } else {
        set_speed_motor(0, 0);
    }

    delayMicroseconds(2000);
}