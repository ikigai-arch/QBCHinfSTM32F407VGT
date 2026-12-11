/* hil_stm32_v2.ino -- Firmware board QBC v2 (H-inf / PI-FR / MPSO-PI) untuk uji T1-T6.
 * Target : STM32F407VGT (DevEBox) -- Arduino IDE + STM32duino (v0.9.0 dikompilasi dengan core 3.1.0;
 *          v0.9.1 hanya mengubah file portabel, belum dikompilasi ulang dengan arduino-cli)
 * Setelan: Board "Generic STM32F4 series", Board part number "Generic F407VGTx",
 *          USB support "CDC (generic 'Serial' supersede U(S)ART)", Optimize "Smallest (-Os default)".
 *
 * Isi folder sketch (semua harus satu folder bernama hil_stm32_v2):
 *   hil_stm32_v2.ino   ini: setup/loop, baris perintah USB, keluaran non-blocking
 *   qbc_core.c/.h      mesin status, proteksi, relai, ramp, logging (C portabel, diuji di PC)
 *   qbc_config.h       semua ambang dengan alasan
 *   ctrl_mux.c/.h      pemilih H-inf / PI / MPSO-PI + anti-windup H-inf
 *   hw_f407.c/.h       TIM1 + ADC1 injected + ISR + watchdog (register-level)
 *   qbc_sim.c/.h       model rata-rata QBC untuk mode SIM (uji meja tanpa daya)
 *   controller_step.c/.h, controller_coeffs.h   H-inf (TIDAK diubah, md5 = pil_stm32)
 *   pi_ctrl.c/.h, pi_params.h                   PI & MPSO-PI (TIDAK diubah, md5 = PIL_PI_MPSO)
 *   test_pc/           harness uji di PC (diabaikan Arduino IDE; lihat test_pc/README.md)
 *
 * Saat boot: PWM mati (PA8 LOW), K1/K2 terbuka, kipas mati, status OFF. Daya hanya bisa naik lewat
 * perintah eksplisit "arm" lalu "ol"/"cl". Daftar perintah: ketik "help" atau lihat PERINTAH_SERIAL_v2.md.
 * Kontrol berjalan di ISR ADC (dipicu TIM1), BUKAN di loop(); loop() hanya mengurus teks USB.
 */
#include <Arduino.h>

#include "src/U8g2/src/U8g2lib.h" //OLED
#include "Wire.h"

extern "C" {
#include "qbc_core.h"
#include "qbc_config.h"
#include "hw_f407.h"
}

/* ---------- keluaran teks non-blocking ----------
 * USBSerial::write() di STM32duino menunggu sampai antrean muat selama DTR aktif, dan
 * "if (Serial)" berisi delay(10). Keduanya tidak dipakai di sini: teks masuk ring buffer dan
 * dikirim hanya sebanyak availableForWrite(). Jika buffer penuh, teks dibuang (dihitung). */
static char     txb[4096];
static uint32_t txh = 0, txt = 0, txdrop = 0;

static void tx_put(const char *s, int n)
{
    for (int i = 0; i < n; i++) {
        uint32_t nx = (txh + 1u) % sizeof(txb);
        if (nx == txt) { txdrop++; return; }
        txb[txh] = s[i];
        txh = nx;
    }
}
static void tx_puts(const char *s) { tx_put(s, (int)strlen(s)); }
static uint32_t tx_free(void) { return (txt + sizeof(txb) - txh - 1u) % sizeof(txb); }

static void tx_flush(void)
{
    if (!Serial.dtr()) { txt = txh; return; }            /* tidak ada terminal: buang */
    while (txt != txh) {
        int room = Serial.availableForWrite();
        if (room <= 0) return;
        uint32_t chunk = (txh >= txt) ? (txh - txt) : (sizeof(txb) - txt);
        if (chunk > (uint32_t)room) chunk = (uint32_t)room;
        Serial.write((const uint8_t *)&txb[txt], chunk);
        txt = (txt + chunk) % sizeof(txb);
    }
}

/* ---------- baris perintah ---------- */
static char rxl[80];
static uint8_t rxn = 0;
static char rep[1400];

static uint32_t oled_err = 0, oled_rec = 0, oled_max_us = 0, oled_hold_until = 0;   /* diagnosa I2C OLED, tampil di "st" */
static volatile bool oled_enabled = true;      /* perintah "oled off|on": uji A/B apakah I2C OLED penyebab reset */

static void handle_line(void)
{
    rxl[rxn] = 0;
    if (strcmp(rxl, "oled off") == 0 || strcmp(rxl, "oled on") == 0) {
        oled_enabled = (rxl[5] == 'o' && rxl[6] == 'n');
        tx_puts(oled_enabled ? "OK oled on\r\n" : "OK oled off (update layar dihentikan)\r\n");
        rxn = 0;
        return;
    }
    if (qbc_command(rxl, rep, sizeof(rep))) tx_puts(rep);
    if (strcmp(rxl, "st") == 0) {
        char t[80];
        snprintf(t, sizeof t, "OLED en=%d err=%lu rec=%lu max_us=%lu\r\n", (int)oled_enabled,
                 (unsigned long)oled_err, (unsigned long)oled_rec, (unsigned long)oled_max_us);
        tx_puts(t);
    }
    rxn = 0;
}

static void poll_rx(void)
{
    while (Serial.available() > 0) {
        int c = Serial.read();
        if (c < 0) break;
        if (c == '!' && rxn == 0) {                      /* darurat: langsung, tanpa menunggu Enter */
            rxl[0] = '!'; rxn = 1; handle_line();
            continue;
        }
        if (c == '\n' || c == '\r') { if (rxn > 0) handle_line(); }
        else if (rxn < sizeof(rxl) - 1u) rxl[rxn++] = (char)c;
    }
}

/*===== Membuat Scheduller sederhana =====*/
#define INTERVAL_UPDATE_DISPLAY         10
#define INTERVAL_WRITE_BUFFER_DISPLAY   500
uint32_t prevTimeWriteBuff = 0;
uint32_t prevTimeUpdateDisplay = 0;

/*===== Membuat Constructor Oled =====*/
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

/*===== Pengiriman Data OLED di pecah supaya meminimalisir blocking =====*/
bool oled_is_transmitting = false;
uint8_t oled_tx_page = 0;

/*===== Membuat struct untuk menyimpan data telemetri =====*/
qbc_snapshot_t telemetry_data;

/* Format angka tanpa printf float: newlib-nano (default Arduino STM32) tidak
 * mendukung "%f", hasilnya string kosong sehingga angka OLED tidak muncul. */
static void fmt1(char *dst, size_t n, float v, const char *unit)
{
    if (!(v == v)) v = 0.0f;                       /* NaN -> 0 */
    int32_t x = (int32_t)(v * 10.0f + (v < 0 ? -0.5f : 0.5f));
    const char *sg = "";
    if (x < 0) { sg = "-"; x = -x; }
    snprintf(dst, n, "%s%ld.%ld%s", sg, (long)(x / 10), (long)(x % 10), unit);
}

/* Kirim OLED per potongan kecil (4 tile = 32 byte data = satu transaksi Wire) dan ukur waktunya.
 * Normal ~4 ms @100 kHz. Bila satu potongan > OLED_SLOW_US (bus macet/NACK karena noise switching; HAL I2C
 * menunggu timeout ~100 ms per transaksi), hitung error, pulihkan bus (9 pulsa SCL + init ulang Wire),
 * lalu jeda OLED_HOLD_MS. Potongan kecil membatasi blok terburuk per iterasi loop ke ~1-2 timeout,
 * jauh di bawah IWDG (500 ms). */
#define OLED_SLOW_US   20000u
#define OLED_HOLD_MS   1000u
#define OLED_STEPS     32u        /* 8 baris x 4 potongan */

static void Oled_I2C_Recover(void)
{
    Wire.end();
    pinMode(PB11, INPUT_PULLUP);                    /* SDA */
    pinMode(PB10, OUTPUT);                          /* SCL */
    for (int i = 0; i < 9; i++) {                   /* lepas slave yang menahan SDA */
        digitalWrite(PB10, LOW);  delayMicroseconds(5);
        digitalWrite(PB10, HIGH); delayMicroseconds(5);
        if (digitalRead(PB11)) break;
    }
    pinMode(PB11, OUTPUT);                          /* kondisi STOP */
    digitalWrite(PB11, LOW);  delayMicroseconds(5);
    digitalWrite(PB10, HIGH); delayMicroseconds(5);
    digitalWrite(PB11, HIGH); delayMicroseconds(5);
    Wire.setSCL(PB10);
    Wire.setSDA(PB11);
    Wire.begin();
    oled_rec++;
}

static void Oled_Update_Display(uint32_t now)
{
    if (!oled_is_transmitting) return;
    if ((int32_t)(now - oled_hold_until) < 0) return;          /* jeda setelah error */

    uint32_t step = oled_tx_page;                              /* dipakai sebagai nomor potongan 0..31 */
    uint32_t t0 = micros();
    u8g2.updateDisplayArea((step & 3u) * 4u, step >> 2, 4, 1);
    uint32_t dt = micros() - t0;
    if (dt > oled_max_us) oled_max_us = dt;

    if (dt > OLED_SLOW_US) {
        oled_err++;
        Oled_I2C_Recover();
        oled_hold_until = now + OLED_HOLD_MS;
        oled_tx_page = 0;                                      /* ulang frame dari awal setelah jeda */
        return;
    }
    if (++oled_tx_page >= OLED_STEPS) oled_is_transmitting = false;
}

static void Oled_Write_Buffer(void)
{
    char buff[20];
    qbc_get_snapshot(&telemetry_data);

    if (telemetry_data.n > 0)
    {
        float efficiency = 0.0f;

        float vo_avg = telemetry_data.vo / telemetry_data.n;
        float vin_avg = telemetry_data.vin / telemetry_data.n;
        float iin_avg = telemetry_data.iin / telemetry_data.n;
        float iout_avg = telemetry_data.iout / telemetry_data.n;
        float duty_avg = (telemetry_data.duty / telemetry_data.n) * 100;

        float p_in = vin_avg * iin_avg;
        float p_out = vo_avg * iout_avg;

        if(p_in > 0.1f)
        {
            efficiency = (p_out / p_in) * 100.0f;
        }

        u8g2.clearBuffer();

        u8g2.setFontMode(1);
        u8g2.setBitmapMode(1);
        u8g2.setFont(u8g2_font_t0_14_tr);
        u8g2.drawLine(0, 31, 128, 31);
        u8g2.drawLine(43, 0, 43, 63);
        u8g2.drawLine(0, 32, 127, 32);
        u8g2.drawLine(44, 0, 44, 63);
        u8g2.drawLine(82, 0, 82, 63);
        u8g2.drawLine(83, 0, 83, 63);

        u8g2.drawStr(11, 13, "Vin");
        fmt1(buff, sizeof(buff), vin_avg, "V");
        u8g2.drawStr(4, 27, buff);
        u8g2.drawStr(53, 13, "Iin");
        fmt1(buff, sizeof(buff), iin_avg, "A");
        u8g2.drawStr(46, 27, buff);
        u8g2.drawStr(7, 46, "Vout");
        fmt1(buff, sizeof(buff), vo_avg, "V");
        u8g2.drawStr(0, 60, buff);
        u8g2.drawStr(49, 46, "Iout");
        fmt1(buff, sizeof(buff), iout_avg, "A");
        u8g2.drawStr(46, 60, buff);
        u8g2.drawStr(92, 45, "Duty");
        fmt1(buff, sizeof(buff), duty_avg, "%");
        u8g2.drawStr(85, 60, buff);
        u8g2.drawStr(93, 13, "Eff.");
        fmt1(buff, sizeof(buff), efficiency, "%");
        u8g2.drawStr(85, 27, buff);

        oled_tx_page = 0;
        oled_is_transmitting = true;
    }
}

void setup()
{
    hw_safe_gpio_early();          /* PA8, K1, K2, kipas = LOW sebelum apa pun */
    Serial.begin(115200);          /* baud diabaikan USB CDC */
    qbc_init();
    hw_init();                     /* TIM1 jalan dengan MOE = 0 (PWM LOW), ADC + ISR aktif */
    
    Wire.setSCL(PB10);
    Wire.setSDA(PB11);
    Wire.begin();
    u8g2.setI2CAddress(0x3C << 1);
    u8g2.begin();

    Oled_Write_Buffer();

    hw_iwdg_start();
    qbc_set_reset_cause(hw_reset_cause());   /* teks boot dibuang bila USB belum tersambung; 'st' dan baris link menampilkan lagi */
    tx_puts("\r\n# " QBC_FW_VERSION "\r\n# reset: ");
    tx_puts(hw_reset_cause());
    tx_puts(hw_clock_is_hse() == 1 ? "  clock: HSE 168 MHz\r\n" : "  clock: HSI (HSE GAGAL) - cek kristal\r\n");
    tx_puts("# PWM OFF, K1/K2 terbuka. Ketik help.\r\n");
    tx_puts("# T,ms,state,ctrl,flags,vref,vo,vin,iin,iout,temp,duty,vo_min,vo_max,faults,isr_us,isr_us_max,ctrl_cyc,ovr,sat_ms\r\n");
}

void loop()
{
    static char line[256];
    static uint32_t last_ms = 0;
    static int last_dtr = -1;
    uint32_t now = millis();

    hw_trace(1);
    hw_service(now);               /* watchdog + deteksi ISR macet */
    hw_trace(2);

    int dtr = Serial.dtr() ? 1 : 0;
    if (dtr != last_dtr) {
        qbc_set_link(dtr);
        if (dtr && last_dtr == 0) {
            tx_puts("# link USB tersambung (reset terakhir: ");
            tx_puts(hw_reset_cause());
            tx_puts(")\r\n");
        }
        last_dtr = dtr;
    }

    hw_trace(3);
    poll_rx();

    hw_trace(4);
    /* event (prioritas), lalu keluaran raw/dump, lalu telemetri */
    int n;
    while (tx_free() > 300u && (n = qbc_poll_event(line, sizeof(line))) > 0) tx_put(line, n);
    for (int k = 0; k < 8 && tx_free() > 300u; k++) {
        if ((n = qbc_poll_output(line, sizeof(line))) <= 0) break;
        tx_put(line, n);
    }
    hw_trace(5);
    if (tx_free() > 300u && (n = qbc_poll_telemetry(now, line, sizeof(line))) > 0) tx_put(line, n);

    if (txdrop && tx_free() > 100u) {
        char t[48];
        int m = snprintf(t, sizeof(t), "# %lu byte teks dibuang (USB lambat)\r\n", (unsigned long)txdrop);
        txdrop = 0;
        tx_put(t, m);
    }
    hw_trace(6);
    tx_flush();
    (void)last_ms;

    /*===== Membuat Schedule Write Buffer Oled =====*/
    if(now - prevTimeWriteBuff >= INTERVAL_WRITE_BUFFER_DISPLAY)
    {
        prevTimeWriteBuff = now;
        hw_trace(7);
        Oled_Write_Buffer();
    }
    
    /*===== Membuat Schedule Update Display Oled =====*/
    if(now - prevTimeUpdateDisplay >= INTERVAL_UPDATE_DISPLAY)
    {
        prevTimeUpdateDisplay = now;
        if (oled_enabled) { hw_trace(8); Oled_Update_Display(now); }
    }
}
