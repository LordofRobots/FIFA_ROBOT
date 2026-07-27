// ============================================================================
//  imu.cpp - BNO08x SHTP driver, heading extraction and recovery
// ============================================================================

#include "imu.h"
#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/spi_master.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "logging.h"
#include "mohawk.h"

static constexpr uint32_t IMU_SPI_HZ = 3000000;
static constexpr size_t IMU_MAX_PACKET = 512;
static constexpr uint8_t IMU_HEADER_LEN = 4;

// While reading a packet the sensor keeps INT low; if it goes high mid-read the
// transfer is aborted rather than clocking in garbage.
static constexpr uint32_t MID_READ_INT_TIMEOUT_US = 200;

static constexpr uint8_t ONE_GO_BUF_SIZE = 52;

static spi_device_handle_t imuYesSpiHandle = nullptr;

// SHTP requires a per-channel outgoing sequence number.
static uint8_t seqNums[6] = {0, 0, 0, 0, 0, 0};

static uint8_t packetBuf[IMU_MAX_PACKET];
static uint8_t one_go_packet_buf[ONE_GO_BUF_SIZE];
static uint8_t rxBuf[IMU_MAX_PACKET];
static uint8_t zeroTxBuf[IMU_MAX_PACKET] = {0}; // Dummy MOSI data for reads

static ParsedReports imu_reports = {0};

// 0 until the handshake finishes; gates read_report().
volatile static int reading_reports = 0;

TaskHandle_t imu_interrupt_task_handle = nullptr;
TaskHandle_t imu_watchdog_task_handle = nullptr;
static TaskHandle_t imu_hard_reset_task_handle = nullptr;
static volatile bool imu_hard_reset_in_progress = false;
static portMUX_TYPE imu_hard_reset_mux = portMUX_INITIALIZER_UNLOCKED;

// Handshake progress: 0 = waiting for the advertisement, 4 = reports enabled.
volatile int completed_first_stage = 0;

volatile float imu_connected = false;
volatile int upside_down = 0;
volatile float yaw = 0;
volatile uint32_t last_int = 0; // millis() of the last serviced interrupt
volatile int setting_up = 1;
float yaw_offset = -179.0;
float yaw_zero_offset = 0.0;
float last_know_yaw = 0;

// ---------------------------------------------------------------------------
//  Set Feature commands (SH-2 0xFD)
//
//  Layout: [0xFD][reportId][flags][sensitivity:2][interval_us:4][batch:4][cfg:4]
//  The interval bytes are little endian:
//    0x8235 =  33 333 us -> 30 Hz
//    0x1388 =   5 000 us -> 200 Hz
//    0x2710 =  10 000 us -> 100 Hz
// ---------------------------------------------------------------------------
const uint8_t cmd_gravity_30hz[17] = {
    0xFD, 0x06, 0x00, 0x00, 0x00,
    0x35, 0x82, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00};

const uint8_t cmd_game_rv_200hz[17] = {
    0xFD, 0x08, 0x00, 0x00, 0x00,
    0x88, 0x13, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00};

const uint8_t cmd_game_rv_100hz[17] = {
    0xFD, 0x08, 0x00, 0x00, 0x00,
    0x10, 0x27, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00};

// INT is level-triggered by the sensor having data; all it does here is wake
// the IMU task, which then owns the SPI bus.
void IRAM_ATTR onIMUInterrupt()
{
    BaseType_t taskWoken = pdFALSE;
    if (imu_interrupt_task_handle != nullptr)
    {
        vTaskNotifyGiveFromISR(imu_interrupt_task_handle, &taskWoken);
    }
    portYIELD_FROM_ISR(taskWoken);
}

static inline int16_t read_le_i16(const uint8_t *p)
{
    return static_cast<int16_t>((static_cast<uint16_t>(p[1]) << 8) | p[0]);
}

// ---------------------------------------------------------------------------
//  SHTP transport
// ---------------------------------------------------------------------------

// Writes one SHTP packet: 4-byte header (length, channel, sequence) + payload.
int shtp_write(uint8_t channel, const uint8_t *payload, uint16_t payloadLen)
{
    if (imuYesSpiHandle == nullptr || channel >= 6 || payloadLen + IMU_HEADER_LEN > IMU_MAX_PACKET)
    {
        return -1;
    }

    uint16_t totalLen = payloadLen + IMU_HEADER_LEN;
    packetBuf[0] = totalLen & 0xFF;
    packetBuf[1] = (totalLen >> 8) & 0x7F; // Bit 15 is the continuation flag
    packetBuf[2] = channel;
    packetBuf[3] = seqNums[channel]++;

    if (payloadLen > 0)
    {
        memcpy(&packetBuf[IMU_HEADER_LEN], payload, payloadLen);
    }

    spi_transaction_t t = {};
    t.length = static_cast<size_t>(totalLen) * 8U;
    t.tx_buffer = packetBuf;

    return (spi_device_transmit(imuYesSpiHandle, &t) == ESP_OK) ? 0 : -1;
}

// Reads one SHTP packet in two transactions: header first to learn the length,
// then the full packet (the sensor repeats the header, which is verified).
//
// Returns the payload length, or a negative error code:
//   -1 SPI failure   -2 bogus length   -3 header mismatch
//   -4 payload larger than outMax      -5 INT went high mid-read
int shtp_read(uint8_t *out, size_t outMax, uint8_t &channel)
{
    if (imuYesSpiHandle == nullptr)
    {
        return -1;
    }

    uint8_t header[IMU_HEADER_LEN];

    spi_transaction_t tHeader = {};
    tHeader.length = IMU_HEADER_LEN * 8U;
    tHeader.rxlength = IMU_HEADER_LEN * 8U;
    tHeader.tx_buffer = zeroTxBuf;
    tHeader.rx_buffer = header;

    if (spi_device_transmit(imuYesSpiHandle, &tHeader) != ESP_OK)
    {
        return -1;
    }

    uint16_t packetLen = (static_cast<uint16_t>(header[1] & 0x7F) << 8) | header[0];
    channel = header[2];

    if (packetLen == 0 || packetLen == 0xFFFF || packetLen < IMU_HEADER_LEN || packetLen > IMU_MAX_PACKET)
    {
        return -2;
    }

    // The sensor must still be asserting INT, otherwise the packet is stale.
    uint32_t waitStartUs = micros();
    while (gpio_get_level(static_cast<gpio_num_t>(BNO08X_INT)) == HIGH)
    {
        if (static_cast<uint32_t>(micros() - waitStartUs) >= MID_READ_INT_TIMEOUT_US)
        {
            return -5;
        }
        __asm__ __volatile__("nop");
    }

    spi_transaction_t tPacket = {};
    tPacket.length = static_cast<size_t>(packetLen) * 8U;
    tPacket.rxlength = static_cast<size_t>(packetLen) * 8U;
    tPacket.tx_buffer = zeroTxBuf;
    tPacket.rx_buffer = packetBuf;

    if (spi_device_transmit(imuYesSpiHandle, &tPacket) != ESP_OK)
    {
        return -1;
    }

    uint16_t fullPacketLen = (static_cast<uint16_t>(packetBuf[1] & 0x7F) << 8) | packetBuf[0];
    if (fullPacketLen != packetLen)
    {
        return -3;
    }

    uint16_t payloadLen = packetLen - IMU_HEADER_LEN;
    if (payloadLen > outMax)
    {
        return -4;
    }

    memcpy(out, &packetBuf[IMU_HEADER_LEN], payloadLen);
    return payloadLen;
}

// Alternative to shtp_read(): grabs a fixed number of bytes in a single
// transaction, trading a possible over-read for one less bus round trip.
// Kept for the fast path; currently unused (read_report uses shtp_read).
int shtp_one_stage_read(uint8_t *out, uint8_t length)
{
    if (imuYesSpiHandle == nullptr || out == nullptr || length < IMU_HEADER_LEN)
    {
        return -1;
    }

    spi_transaction_t tPacket = {};
    tPacket.length = static_cast<size_t>(length) * 8U;
    tPacket.rxlength = static_cast<size_t>(length) * 8U;
    tPacket.tx_buffer = zeroTxBuf;
    tPacket.rx_buffer = one_go_packet_buf;

    if (spi_device_transmit(imuYesSpiHandle, &tPacket) != ESP_OK)
    {
        return -1;
    }

    uint16_t packetLen = (static_cast<uint16_t>(one_go_packet_buf[1] & 0x7F) << 8) | one_go_packet_buf[0];

    if (packetLen == 0 || packetLen == 0xFFFF || packetLen < IMU_HEADER_LEN || packetLen > length)
    {
        return -4;
    }

    uint16_t payloadLen = packetLen - IMU_HEADER_LEN;

    memcpy(out, &one_go_packet_buf[IMU_HEADER_LEN], payloadLen);
    return payloadLen;
}

// ---------------------------------------------------------------------------
//  Report parsing
// ---------------------------------------------------------------------------

// Walks a reports-channel payload, which may contain several concatenated
// reports, and fills in whichever of gravity / game RV are present. Unknown
// report IDs stop the walk because their length is unknown.
int parse_sensor_payload_gravity_game_rv(const uint8_t *payload, size_t payloadLen, ParsedReports &out)
{
    if (payload == nullptr || payloadLen == 0)
    {
        return -1;
    }

    size_t cursor = 0;
    while (cursor < payloadLen)
    {
        uint8_t reportId = payload[cursor];
        size_t reportLen = 0;

        if (reportId == REPORT_ID_BASE_TIMESTAMP)
        {
            reportLen = 5;
        }
        else if (reportId == REPORT_ID_GRAVITY)
        {
            reportLen = 10;
        }
        else if (reportId == REPORT_ID_GAME_RV)
        {
            reportLen = 12;
        }
        else
        {
            break;
        }

        if (cursor + reportLen > payloadLen)
        {
            break;
        }

        const uint8_t *r = &payload[cursor];
        if (reportId == REPORT_ID_GRAVITY)
        {
            out.gravity.valid = true;
            out.gravity.seq = r[1];
            out.gravity.status = static_cast<uint8_t>(r[2] & 0x03);
            // Q8: divide by 2^8.
            out.gravity.x = static_cast<float>(read_le_i16(&r[4])) / 256.0f;
            out.gravity.y = static_cast<float>(read_le_i16(&r[6])) / 256.0f;
            out.gravity.z = static_cast<float>(read_le_i16(&r[8])) / 256.0f;
        }
        else if (reportId == REPORT_ID_GAME_RV)
        {
            out.gameRv.valid = true;
            out.gameRv.seq = r[1];
            out.gameRv.status = static_cast<uint8_t>(r[2] & 0x03);
            // Q14: divide by 2^14.
            out.gameRv.i = static_cast<float>(read_le_i16(&r[4])) / 16384.0f;
            out.gameRv.j = static_cast<float>(read_le_i16(&r[6])) / 16384.0f;
            out.gameRv.k = static_cast<float>(read_le_i16(&r[8])) / 16384.0f;
            out.gameRv.real = static_cast<float>(read_le_i16(&r[10])) / 16384.0f;
        }

        cursor += reportLen;
    }

    return 0;
}

// ---------------------------------------------------------------------------
//  Reset / recovery
//
//  CS is driven by the SPI peripheral, so these helpers are only needed for the
//  idle state before the bus is set up.
// ---------------------------------------------------------------------------

static inline void imu_deselect()
{
    gpio_set_level(static_cast<gpio_num_t>(BNO08X_CS), 1);
}

static inline void imu_select()
{
    gpio_set_level(static_cast<gpio_num_t>(BNO08X_CS), 0);
}

// Reset needs a 10 ms low pulse, so it runs in a throwaway task rather than
// blocking whichever task noticed the fault.
static void imu_hard_reset_task(void *param)
{
    (void)param;
    digitalWrite(IO_PINS[3], HIGH);
    gpio_set_level(static_cast<gpio_num_t>(BNO08X_RST), 0);
    vTaskDelay(10);
    gpio_set_level(static_cast<gpio_num_t>(BNO08X_RST), 1);

    portENTER_CRITICAL(&imu_hard_reset_mux);
    imu_hard_reset_in_progress = false;
    imu_hard_reset_task_handle = nullptr;
    portEXIT_CRITICAL(&imu_hard_reset_mux);

    vTaskDelete(nullptr);
}

// Spawns the reset task, ignoring the request if one is already running.
void imu_hard_reset()
{
    bool can_start = false;

    portENTER_CRITICAL(&imu_hard_reset_mux);
    if (!imu_hard_reset_in_progress && imu_hard_reset_task_handle == nullptr)
    {
        imu_hard_reset_in_progress = true;
        can_start = true;
    }
    portEXIT_CRITICAL(&imu_hard_reset_mux);

    if (!can_start)
    {
        return;
    }

    BaseType_t result = xTaskCreatePinnedToCore(
        imu_hard_reset_task,
        "ImuHardResetTask",
        2048,
        nullptr,
        1,
        &imu_hard_reset_task_handle,
        1);

    if (result != pdPASS)
    {
        portENTER_CRITICAL(&imu_hard_reset_mux);
        imu_hard_reset_in_progress = false;
        imu_hard_reset_task_handle = nullptr;
        portEXIT_CRITICAL(&imu_hard_reset_mux);
    }
}

// Reset over SHTP instead of the RST pin. Unused: the pin is more reliable when
// the sensor has stopped responding.
void imu_soft_reset()
{
    uint16_t id_request = 0x01;
    int err = shtp_write(SHTP_CHANNEL_EXEC, (uint8_t *)&id_request, 1);
    if (err != ESP_OK)
    {
        Serial.printf("Write error!\n");
    }
}

bool imu_setup_spi_master()
{
    pinMode(BNO08X_CS, OUTPUT);
    pinMode(BNO08X_RST, OUTPUT);
    pinMode(BNO08X_INT, INPUT_PULLUP);
    imu_deselect();
    gpio_set_level(static_cast<gpio_num_t>(BNO08X_RST), 1);

    spi_bus_config_t buscfg = {};
    buscfg.sclk_io_num = AUX_PINS[2];
    buscfg.miso_io_num = AUX_PINS[4];
    buscfg.mosi_io_num = AUX_PINS[3];
    buscfg.quadwp_io_num = -1;
    buscfg.quadhd_io_num = -1;
    buscfg.max_transfer_sz = IMU_MAX_PACKET;

    spi_device_interface_config_t devcfg = {};
    devcfg.cs_ena_pretrans = 10;
    devcfg.clock_speed_hz = IMU_SPI_HZ;
    devcfg.mode = 3; // CPOL=1, CPHA=1
    devcfg.spics_io_num = BNO08X_CS;
    devcfg.queue_size = 1;
    devcfg.flags = 0;

    // ESP_ERR_INVALID_STATE means the bus was already initialised, which is
    // fine here (e.g. after a re-init).
    esp_err_t err = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        return false;
    }

    err = spi_bus_add_device(SPI2_HOST, &devcfg, &imuYesSpiHandle);
    if (err != ESP_OK)
    {
        return false;
    }

    return true;
}

// Called periodically: if no interrupt has been serviced recently, tear the
// driver state down and restart the handshake from scratch.
void imu_watchdog()
{
    uint32_t now = millis();

    if (now > last_int + IMU_WATCHDOG_DELAY_MS)
    {
        last_int = now;

        // Drop back to "disconnected": pid_task_handler sees imu_connected == 0
        // and stops holding heading.
        imu_connected = 0;
        reading_reports = 0;
        setting_up = 1;
        completed_first_stage = 0;

        mohawk_set_overlay_enabled(MOHAWK_IMU_DROP, 1);
        log(LOG_IMU_STRING, "Watchdog triggered", 1);
        imu_hard_reset();
    }
}

void imu_set_zero()
{
    yaw_zero_offset += yaw;
}

// ---------------------------------------------------------------------------
//  Per-interrupt report read
// ---------------------------------------------------------------------------
int read_report()
{
    if (!reading_reports)
        return -1;

    last_int = millis(); // Feeds imu_watchdog()

    uint8_t channel = 0xFF;
    int payloadLen = shtp_read(rxBuf, sizeof(rxBuf), channel);

    if (payloadLen == -4)
    {
        Serial.printf("buf size! \n");
        return -1;
    }
    else if (payloadLen == -1)
    {
        Serial.printf("spi err! \n");
        return -1;
    }

    int pars_err = parse_sensor_payload_gravity_game_rv(rxBuf, static_cast<size_t>(payloadLen), imu_reports);

    if (pars_err != ESP_OK)
    {
        Serial.printf("Parsing error!\n");
        return -1;
    }

    // Gravity Z is about -9.8 upright; anything above -7 means it is flipped.
    int flipped = imu_reports.gravity.z > -7.0 ? 1 : 0;

    upside_down = flipped;

    if (imu_reports.gameRv.valid)
    {
        float x = imu_reports.gameRv.i;
        float y = imu_reports.gameRv.j;
        float z = imu_reports.gameRv.k;
        float w = imu_reports.gameRv.real;

        // Standard quaternion -> yaw, negated so clockwise is positive.
        float yaw_raw = atan2f(2.0f * (w * z + x * y),
                               1.0f - 2.0f * (y * y + z * z));
        yaw_raw = -yaw_raw * 180.0f / PI;

        float new_yaw = yaw_raw + yaw_offset - yaw_zero_offset;

        // circle wrap around logic
        float abs_yaw = fabs(new_yaw);
        int fix_direction = new_yaw < 0 ? 1 : -1;
        if (abs_yaw > 180)
        {
            new_yaw = (360 - abs_yaw) * fix_direction;
        }

        yaw = new_yaw;
        last_know_yaw = yaw; // Survives a reset; see imu_setup_loop

        log(LOG_IMU_DEBUG, "RAW  ZERO_OFFSET  YAW_OFFSET  YAW", yaw_raw, yaw_zero_offset, yaw_offset, new_yaw);
    }

    log(LOG_YAW, yaw, upside_down);
    return 0;
}

// ---------------------------------------------------------------------------
//  Setup and report-enable handshake
// ---------------------------------------------------------------------------
void imu_setup()
{
    imu_setup_spi_master();

    pinMode(BNO08X_INT, INPUT_PULLUP);
    pinMode(IO_PINS[3], OUTPUT);
    attachInterrupt(digitalPinToInterrupt(BNO08X_INT), onIMUInterrupt, FALLING);

    // The reset completing is what kicks the handshake off, via the INT line.
    imu_hard_reset();

    log(LOG_IMU_STRING, "IMU setup enter", 0);
}

void set_report(const uint8_t *report_cmd)
{
    int err = shtp_write(SHTP_CHANNEL_CONTROL, report_cmd, 17);
    if (err != ESP_OK)
    {
        Serial.printf("Report set error!\n");
    }
}

// Handshake state machine, one step per interrupt:
//
//   stage 0 -> read the SHTP advertisement on channel 0
//   stage 1 -> enable gravity  @ 30 Hz
//   stage 2 -> enable game RV  @ 100 Hz
//   stage 3 -> re-send gravity, then go live
//
// Gravity is sent twice because the sensor may drop the first Set Feature while
// it is still settling after reset.
//
// `pid_setpoint` is accepted for call-site symmetry but is not used.
void imu_setup_loop(float pid_setpoint)
{
    (void)pid_setpoint;

    if (setting_up)
    {
        log(LOG_IMU_STRING, "entered setup loop", 0);

        // Nothing to read unless the sensor is asserting INT.
        if (gpio_get_level(static_cast<gpio_num_t>(BNO08X_INT)) == HIGH)
        {
            return;
        }

        if (completed_first_stage == 1)
        {
            completed_first_stage = 2;

            set_report(cmd_gravity_30hz);
            return;
        }

        if (completed_first_stage == 2)
        {
            completed_first_stage = 3;

            set_report(cmd_game_rv_100hz);
            return;
        }

        if (completed_first_stage == 3)
        {
            completed_first_stage = 4;

            set_report(cmd_gravity_30hz);

            reading_reports = 1;
            imu_connected = 1;
            setting_up = 0;

            // Re-reference the fresh sensor frame onto the heading we had
            // before the reset, so a drop-out does not spin the robot.
            yaw_offset = 180 + last_know_yaw + yaw_zero_offset;
            return;
        }

        digitalWrite(IO_PINS[3], LOW);

        uint8_t channel = 0xFF;
        int payloadLen = shtp_read(rxBuf, sizeof(rxBuf), channel);
        if (payloadLen <= 0)
        {
            Serial.printf("Read error! \n");
            return;
        }

        // The advertisement arrives on the SHTP command channel; that is our
        // signal that the sensor is alive and ready for Set Feature commands.
        if (completed_first_stage == 0 && channel == SHTP_CHANNEL_SHTP_COMMNAD)
        {
            completed_first_stage = 1;
            return;
        }

        // Reset-complete notice on the exec channel; nothing to do but consume it.
        if (channel == SHTP_CHANNEL_EXEC)
        {
            return;
        }
    }
}
