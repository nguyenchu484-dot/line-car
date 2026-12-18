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
//r 2. PIN & BIEN TOAN CUC
//r ============================================================================
//g SENSOR LINE PIN (D2=25 & D7=26 dang tat doc analog; mat giua la D4=i3 va D5=i4)
const uint8_t sensor_line_PIN[8] = {39, 25, 36, 34, 35, 32, 26, 33};
const bool    sensor_is_adc1[8]  = {true, false, true, true, true, true, false, true};

int16_t sensor_distance[8] = {-2800, -2000, -1200, -400, 400, 1200, 2000, 2800};
int16_t valS_max[8] = {0, 4095, 0, 0, 0, 0, 4095, 0};
int16_t valS_min[8] = {4095, 0, 4095, 4095, 4095, 4095, 0, 4095};
int32_t valS_ChuanHoa[8];

//g ĐC A PIN (Banh trai)
const uint8_t AIN1_PIN = 16;
const uint8_t AIN2_PIN = 17;
const uint8_t PWA_PIN  = 5;

//g ĐC B PIN (Banh phai)
const uint8_t BIN1_PIN = 22;
const uint8_t BIN2_PIN = 21;
const uint8_t PWB_PIN  = 19;

const uint8_t STBY     = 18; //w on/off driver

//w speed
volatile int16_t min_speed  = -140;
volatile int16_t max_speed  = 255;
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
uint32_t thoi_diem_dem_vach = 0;
uint8_t dem_khung_vach      = 0;
const uint32_t CHO_VACH_MAC_DINH = 2500;
const uint32_t CHO_VACH_SAU_NE   = 500;
uint32_t thoi_gian_cho_vach      = CHO_VACH_MAC_DINH;

//w Bien dem sieu am (dat o day de quay_dau_180() reset duoc)
uint32_t last_hcSr04 = 0;
uint8_t  count_vat   = 0;
uint8_t  miss_vat    = 0;

// [WEB] Bien phuc vu hien thi va dieu khien tren dien thoai
volatile bool is_calibrating   = false;
volatile bool enable_dem_vach  = false;
volatile bool req_start        = false;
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
    for (int i = 0; i < 8; i++) {
        if (!sensor_is_adc1[i]) continue;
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
    for (int i = 0; i < 8; i++) {
        if (!sensor_is_adc1[i]) continue;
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

    ledcSetup(0, 27000, 8);
    ledcAttachPin(PWA_PIN, 0);
    ledcSetup(1, 27000, 8);
    ledcAttachPin(PWB_PIN, 1);
}

void set_speed_motor(int16_t speed_left, int16_t speed_right) {
    if (speed_left > max_speed) speed_left = max_speed;
    if (speed_left < min_speed) speed_left = min_speed;
    if (speed_right > max_speed) speed_right = max_speed;
    if (speed_right < min_speed) speed_right = min_speed;

    cur_spd_L = speed_left;  // [WEB]
    cur_spd_R = speed_right;

    //w trai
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

    //w phai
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
    return sensor_is_adc1[i] ? analogRead(sensor_line_PIN[i]) : 0;
}

void FUN_SENSOR_LINE() {
    is_calibrating = true; // [WEB]
    is_running = false;
    uint32_t start_time = millis();
    uint32_t last_cal_print = 0;

    for (int8_t i = 0; i < 8; i++) {
        if (sensor_is_adc1[i]) {
            valS_min[i] = 4095;
            valS_max[i] = 0;
        } else {
            valS_min[i] = 0;
            valS_max[i] = 4095;
        }
    }

    Serial.println("START QUET MIN/MAX TRONG 2s (D1 -> D8)");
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
            valS_ChuanHoa[i] = (valS_max[i] > valS_min[i])
                ? map(clamped, valS_min[i], valS_max[i], 0, 1000) : 0;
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
        int16_t val = constrain(doc_1_mat(i), valS_min[i], valS_max[i]);
        valS_ChuanHoa[i] = (valS_max[i] > valS_min[i])
            ? map(val, valS_min[i], valS_max[i], 0, 1000) : 0;
        if (valS_ChuanHoa[i] > 450) bits |= (1 << i); // [WEB]
    }
    sensor_bits = bits; // [WEB]

    int32_t sum_MAU = 0, sum_TU = 0;
    for (int8_t i = 0; i <= 7; i++) {
        sum_MAU += valS_ChuanHoa[i];
        sum_TU  += valS_ChuanHoa[i] * sensor_distance[i];
    }

    error = (sum_MAU > 200) ? (sum_TU / sum_MAU) : last_error;
    return error;
}

void PID() {
    static int32_t sum_error = 0;
    sum_error += error;
    sum_error = constrain(sum_error, -5000, 5000);
    if (abs(error) < 50) sum_error = 0;

    int16_t delta_error = error - last_error;
    int32_t pid = (Kp * error + Kd * delta_error + Ki * sum_error) / 1000;
    last_error = error;

    // int16_t giam_cua = (abs(error) * 25L) / 2800;
    // int16_t giam_dao = (abs(delta_error) * 15L) / 1000;
    // int16_t cur_base = constrain(base_speed - giam_cua - giam_dao, 150, base_speed);
    int16_t spd_L = base_speed - pid;
    int16_t spd_R = base_speed + pid;
    set_speed_motor(spd_L, spd_R);
    // int16_t spd_L = cur_base - pid;
    // int16_t spd_R = cur_base + pid;
    // set_speed_motor(spd_L, spd_R);

    err_abs_sum += abs(error); // [WEB]
    err_samples++;             // [WEB]

    // if (millis() - last_print >= 250) {
    //     last_print = millis();
    //     Serial.print("Norm[D1..D8]: ");
    //     for (int8_t i = 0; i < 8; i++) Serial.printf("%4ld ", valS_ChuanHoa[i]);
    //     Serial.printf("| Err:%5d | L:%4d R:%4d\n", error, spd_L, spd_R);
    // }
}

//r ============================================================================
//r 6. QUAY ĐẦU 180 ĐỘ AND CHECK VẠCH
//r ============================================================================
void quay_dau_180() {
    int16_t toc_do_nhanh = 140;
    int16_t toc_do_cham  = 105;

    set_speed_motor(toc_do_nhanh, -toc_do_nhanh);
    uint32_t bat_dau = millis();
    while (millis() - bat_dau < 650) {
        bool con_line = false;
        for (int8_t i = 2; i <= 5; i++) {
            int16_t val = map(constrain(doc_1_mat(i), valS_min[i], valS_max[i]), valS_min[i], valS_max[i], 0, 1000);
            if (val > 400) {
                con_line = true;
                break;
            }
        }
        if (!con_line) break;
        delay(2);
    }

    delay(230);

    set_speed_motor(toc_do_cham, -toc_do_cham);
    while (true) {
        int16_t mat_giua_1 = map(constrain(doc_1_mat(3), valS_min[3], valS_max[3]), valS_min[3], valS_max[3], 0, 1000);
        int16_t mat_giua_2 = map(constrain(doc_1_mat(4), valS_min[4], valS_max[4]), valS_min[4], valS_max[4], 0, 1000);
        if (mat_giua_1 > 700 || mat_giua_2 > 700) break;
        delay(2);
    }

    set_speed_motor(-80, 80);
    delay(25);
    set_speed_motor(0, 0);

    last_error = 0;
    dang_de_vach = true;
    dem_khung_vach = 0;
    thoi_diem_dem_vach = millis();
    thoi_gian_cho_vach = CHO_VACH_MAC_DINH;
    count_vat = miss_vat = 0;
    last_hcSr04 = millis();
}

void kiem_tra_vach() {
    if (millis() - thoi_diem_dem_vach < thoi_gian_cho_vach) {
        dem_khung_vach = 0;
        return;
    }

    uint8_t so_mat_den = 0;
    for (int8_t i = 0; i < 8; i++) {
        if (sensor_is_adc1[i] && valS_ChuanHoa[i] > 650) so_mat_den++;
    }

    if (so_mat_den >= 5) {
        dem_khung_vach++;
        if (dem_khung_vach >= 4 && !dang_de_vach) {
            dang_de_vach = true;
            so_vach++;
            thoi_diem_dem_vach = millis();
            thoi_gian_cho_vach = CHO_VACH_MAC_DINH;
            if (so_vach == 2) {
                quay_dau_180();
            } else if (so_vach == 3) {
                is_running = false;
                set_speed_motor(0, 0);
            }
        }
    } else if (so_mat_den <= 3) {
        dang_de_vach = false;
        dem_khung_vach = 0;
    }
}

//r ============================================================================
//r 7. NE VAT CAN PHAI (GON: GD1 VUOT VAT PHAI + GD2 VONG TRAI TIM LINE)
//r ============================================================================
const uint8_t trig_PIN = 13, echo_PIN = 27;
const float   kc_ne    = 18.0f;

float doc_khoang_cach_cm() {
    digitalWrite(trig_PIN, LOW);  delayMicroseconds(2);
    digitalWrite(trig_PIN, HIGH); delayMicroseconds(10);
    digitalWrite(trig_PIN, LOW);
    uint32_t t = pulseIn(echo_PIN, HIGH, 6000);
    return (t == 0) ? 999.0f : (t * 0.0343f) / 2.0f;
}

void ne_vat_can_phai() {
    // GD1: Vuot vat can ben phai (Nhip 3 = 580ms, Nhip 5 = 350ms, nghi 20ms tranh soc dao chieu)
    set_speed_motor(-70, -70);  delay(30);
    set_speed_motor(0, 0);      delay(20);
    set_speed_motor(180, -140); delay(280); // Xoay mui sang phai
    set_speed_motor(0, 0);      delay(20);
    set_speed_motor(165, 160);  delay(350); // Chay cheo tach than xe
    set_speed_motor(0, 0);      delay(20);
    set_speed_motor(-140, 180); delay(260); // Tra lai sang trai song song vat can
    set_speed_motor(0, 0);      delay(20);
    set_speed_motor(165, 160);  delay(350); // Di thang vuot vat can

    // GD2-V1: Re trai gat cho den khi cham mat giua D4/D5 (nguong 450, bo qua 250ms dau)
    error = last_error = 0;
    uint32_t t0 = millis();
    uint8_t hit = 0;
    set_speed_motor(100, 165);
    while (millis() - t0 < 4500) {
        ChuanHoa_trongTam();
        if (millis() - t0 >= 250) {
            if (valS_ChuanHoa[3] > 450 || valS_ChuanHoa[4] > 450) {
                if (++hit >= 3) break;
            } else hit = 0;
        }
        delay(1);
    }
    if (hit < 3) { set_speed_motor(0, 0); is_running = false; return; }

    int16_t err_luu = error;
    set_speed_motor(-80, -80); delay(20);
    set_speed_motor(0, 0);     delay(15);

    // GD2-V2: Tien 150ms xac dinh huong va khoa mat cuoi cung thay den
    t0 = millis();
    set_speed_motor(100, 95);
    while (millis() - t0 < 150) {
        ChuanHoa_trongTam();
        for (int8_t i = 0; i < 8; i++) {
            if (sensor_is_adc1[i] && valS_ChuanHoa[i] > 450) { err_luu = error; break; }
        }
        delay(1);
    }

    // GD2-V3: Neu D4/D5 lech khoi line thi xoay can tam theo err_luu
    ChuanHoa_trongTam();
    if (valS_ChuanHoa[3] <= 450 && valS_ChuanHoa[4] <= 450) {
        set_speed_motor(0, 0); delay(20);
        if (err_luu > 0) set_speed_motor(-90, 115); // Xoay trai
        else             set_speed_motor(115, -90); // Xoay phai
        t0 = millis(); hit = 0;
        while (millis() - t0 < 600) {
            ChuanHoa_trongTam();
            if (valS_ChuanHoa[3] > 450 || valS_ChuanHoa[4] > 450) {
                if (++hit >= 2) break;
            } else hit = 0;
            delay(1);
        }
    }

    set_speed_motor(0, 0);
    error = last_error = 0;
    count_vat = miss_vat = 0;
    last_hcSr04 = millis();
    dang_de_vach = false;
    dem_khung_vach = 0;
    thoi_diem_dem_vach = millis();
    thoi_gian_cho_vach = CHO_VACH_SAU_NE;
}

bool kiem_tra_vat_can() {
    if (millis() - last_hcSr04 < 60) return false;
    last_hcSr04 = millis();
    float kc = doc_khoang_cach_cm();
    if (kc >= 2.0f && kc <= kc_ne) {
        miss_vat = 0;
        if (++count_vat >= 2) {
            count_vat = 0;
            ne_vat_can_phai();
            return true;
        }
    } else if (kc < 900.0f || ++miss_vat >= 2) {
        count_vat = miss_vat = 0;
    }
    return false;
}

//r ============================================================================
//r 8. [WEB] WEB SERVER CHAY TREN CORE 0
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
            req_start = true;
        } else if (a == "stop") {
            req_start  = false;
            is_running = false;
            set_speed_motor(0, 0);
        } else if (a == "cal") {
            req_calibrate = true;
        } else if (a == "save") {
            save_settings();
        } else if (a == "reset_err") {
            err_abs_sum = 0; err_samples = 0; so_vach = 0; dang_de_vach = false; dem_khung_vach = 0;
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
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.printf("\n>>> TU PHAT WIFI: %s | Pass: %s\n", AP_SSID, AP_PASS);
    Serial.println(">>> Mo trinh duyet vao: http://192.168.4.1");

    setup_web_routes();
    for (;;) {
        server.handleClient();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

//r ============================================================================
//r 9. SETUP - LOOP
//r ============================================================================
void setup() {
    Serial.begin(115200);
    analogReadResolution(12);
    for (int i = 0; i < 8; i++) pinMode(sensor_line_PIN[i], INPUT);
    pinMode(trig_PIN, OUTPUT);
    digitalWrite(trig_PIN, LOW);
    pinMode(echo_PIN, INPUT);

    load_settings(); //w [WEB]
    motor_init();
    set_speed_motor(0, 0);

    xTaskCreatePinnedToCore(wifiTask, "WiFiWebTask", 10240, NULL, 1, NULL, 0); // [WEB]
    Serial.println("San sang! Mo Web tren dien thoai hoac go 'c' de chay, 's' de dung.");
}

void loop() {
    if (req_start) { // [WEB]
        req_start = false;
        last_error = 0; err_abs_sum = 0; err_samples = 0;
        so_vach = 1; dang_de_vach = true; dem_khung_vach = 0;
        thoi_diem_dem_vach = millis();
        thoi_gian_cho_vach = CHO_VACH_MAC_DINH;
        count_vat = miss_vat = 0; last_hcSr04 = millis();
        is_running = true;
    }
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
            so_vach = 1; dang_de_vach = true; dem_khung_vach = 0;
            thoi_diem_dem_vach = millis();
            thoi_gian_cho_vach = CHO_VACH_MAC_DINH;
            count_vat = miss_vat = 0; last_hcSr04 = millis();
            is_running = true;
        } else if (cmd == 's' || cmd == 'S') {
            Serial.println(">>> DUNG!");
            req_start  = false;
            is_running = false;
            set_speed_motor(0, 0);
        }
    }

    ChuanHoa_trongTam();

    if (is_running) {
        uint8_t vach_truoc = so_vach;
        if (enable_dem_vach) kiem_tra_vach();
        if (!is_running || so_vach != vach_truoc) return;
        if (kiem_tra_vat_can()) return;
        PID();
    } else {
        set_speed_motor(0, 0);
    }

    delayMicroseconds(2000);
}
