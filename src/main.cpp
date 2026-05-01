/* Library Includes*/
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_LSM6DSO32.h>
#include <Adafruit_BMP280.h>
#include <SD.h>
#include <SPI.h>
#include <FreeRTOS.h>
#include <queue.h>
#include <NimBLEDevice.h>

/* Pin definitions */
#define I2C_SDA 12 //I2C pins
#define I2C_SCL 13
#define SPI_SCK 2 //SPI/SD card pins
#define SPI_MOSI 3
#define SPI_MISO 1
#define SPI_CS 4

/* Logging settings */
#define LOGRATE 50    // Hz
#define BUFFERLENGTH 10
#define LINE_BUF_LEN 100

/* BLE settings */
#define SERVICE_UUID "12345678-1234-1234-1234-123456789abc"
#define TX_CHAR_UUID "12345678-1234-1234-1234-123456789abd"  // device -> app (notify)
#define RX_CHAR_UUID "12345678-1234-1234-1234-123456789abe"  // app -> device (write)

/* Sensor data structure */
typedef struct {
  uint32_t time; // ms
  float temp; // C
  float pressure; // kPa
  float altitude; // m
  float ax, ay, az; // m/s^2
  float gx, gy, gz; // deg/s
} dataStruct;

/* Sensor objects */
Adafruit_LSM6DSO32 imu;
Adafruit_BMP280    bmp;

/* Data buffers and logging */
dataStruct dataBuffer1[BUFFERLENGTH];
dataStruct dataBuffer2[BUFFERLENGTH];
bool useBuffer1 = true;
QueueHandle_t logQueue; // RTOS queue for logging correct buffer

/* Logging filename, changes based on if previous log exists */
char logFilename[15];

/* Volatile flags for inturupts*/
volatile bool deviceConnected = false;
volatile bool isInit = false;
volatile bool isAdvertising = false;

/* Global Variables */
bool imu_connected = false;
bool bmp_connected = false;
uint8_t bmpAddr = 0x00; // Current BMP280 I2C address (0x76 or 0x77)
bool SD_connected = false;
bool isLaunched = false;
float launchAltitude = 0.0f;
uint32_t launchTime = 0;

/* BLE characteristic object */
NimBLECharacteristic* pTxChar = nullptr;

/* Function prototypes */
void compSetup(void);
void BLESetup(void);
bool initBmp(uint8_t addr);
void bleSend(const char *msg);
void getNextLogFilename(char *name);
void getData(dataStruct *buf);
void getBufferLine(char *line, const dataStruct &data);
void logCircular(uint8_t index);
void logBuffer(bool whichBuffer);
void checkBmp(void);
void SensorTask(void *pvParameters);
void LoggingTask(void *pvParameters);

/* BLE Callbacks*/
class ServerCallbacks : public NimBLEServerCallbacks { // Connection callback
  void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
    deviceConnected = true;
    isAdvertising   = false;
  }
  void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
    deviceConnected = false;
  }
};

class RxCallbacks : public NimBLECharacteristicCallbacks { // Receiving data callback
  void onWrite(NimBLECharacteristic* pChar, NimBLEConnInfo& connInfo) override {
    /*
    Get value from Phone app
    If value is 0x01, set isInit to true to start logging after takeoff detection
    Otherwise de-init
    */
    std::string val = pChar->getValue();
    if (!val.empty()) {
      Serial.printf("BLE RX: 0x%02X (%d bytes)\n", (uint8_t)val[0], val.size());
      if (val[0] == 0x01) {
        isInit = true;
        Serial.println("BLE: init command received");
        bleSend("ACK: init OK");
      } else {
        isInit = false;
        Serial.printf("BLE: unknown command 0x%02X\n", (uint8_t)val[0]);
      }
    } else {
      Serial.println("BLE RX: empty write");
    }
  }
};

void setup() {
  /*
  Initialise serial, components e.g. IMU, BMP and SD, and BLE.
  Then start the two RTOS tasks for sensor reading and logging.
  Confirm initialisation status of components over serial and BLE (if connected)
  */
  Serial.begin(9600);
  delay(100);
  Serial.println("Initialising...");

  compSetup();
  BLESetup();

  logQueue = xQueueCreate(2, sizeof(bool));
  xTaskCreatePinnedToCore(SensorTask,  "SensorTask",  4096, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(LoggingTask, "LoggingTask", 4096, NULL, 1, NULL, 0);

  char initMsg[80];
  snprintf(initMsg, sizeof(initMsg), "Init - IMU:%s SD:%s BMP:%s",
           imu_connected ? "OK" : "FAIL",
           SD_connected  ? "OK" : "FAIL",
           bmp_connected ? "OK" : "FAIL");
  Serial.println(initMsg);
  if (deviceConnected) {
    bleSend(initMsg);
  }
  Serial.println("Finished Initialising");
}

/* Main loop does nothing, all work is done in FreeRTOS tasks */
void loop() {
}

void SensorTask(void *pvParameters) {
  /*
  Sensor Task, runs at LOGRATE Hz
  Before launch: continuously read sensors into a circular buffer, checking for launch condition (ay > 4g)
  After launch: read sensors into one of two buffers, alternating every BUFFERLENGTH samples
  Also checks BMP280 connectivity every second and sends status updates over BLE until init command received
  */
  static uint8_t  indexCircular = 0; // Pre-launch index
  static uint8_t  bufferIndex   = 0; // Post-launch index for current buffer
  static uint32_t lastLogTime   = 0; // For rate-limiting the loop to LOGRATE

  for (;;) {
    /* Restart advertising only before launch if phone disconnects*/
    if (!isLaunched && !deviceConnected && !isAdvertising) {
      NimBLEDevice::startAdvertising(0);
      isAdvertising = true;
      Serial.println("BLE: restarting advertising");
    }

    /* Rate-limit to LOGRATE Hz */
    uint32_t now = millis();
    if (now - lastLogTime < (1000u / LOGRATE)) {
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    lastLogTime = now;

    /* Re-check BMP every second in case address changed */
    static uint32_t lastBmpCheck  = 0;
    static uint32_t lastStatusMsg = 0;
    if (now - lastBmpCheck >= 1000u) {
      lastBmpCheck = now;
      checkBmp();
    }

    /* Send periodic status over BLE until app sends init command */
    if (!isInit && deviceConnected && now - lastStatusMsg >= 1000u) {
      lastStatusMsg = now;
      char status[80];
      snprintf(status, sizeof(status), "Status - IMU:%s SD:%s BMP:%s",
               imu_connected ? "OK" : "FAIL",
               SD_connected  ? "OK" : "FAIL",
               bmp_connected ? "OK" : "FAIL");
      bleSend(status);
    }

    if (!isInit) {
      /* No init so skip the rest of the loop */
      continue;
    }

    /*
    Pre-Launch: read sensors into circular buffer, checking for launch condition (ay > 4g)
    Launch: Define starting time and altitude, log circular buffer to SD, send BLE message, stop advertising and disconnect phone
    */
    if (!isLaunched) {
      getData(&dataBuffer1[indexCircular]);
      if (abs(dataBuffer1[indexCircular].ay) > 4.0f) {
        isLaunched = true;
        bufferIndex = 0;
        launchTime = millis();
        launchAltitude = bmp_connected ? bmp.readAltitude(1013.25f) : 0.0f; //If connected, use bmp altitude as reference, otherwise 0.0f and hope for the best
        Serial.println("Launch detected");
        logCircular(indexCircular); // Log circular buffer function
        bleSend("Launch detected");
        NimBLEDevice::stopAdvertising();
        if (deviceConnected) NimBLEDevice::getServer()->disconnect(0);
        isAdvertising   = false;
        deviceConnected = false;
      }
      else {
        // Increase index if not launched
        indexCircular = (indexCircular + 1) % BUFFERLENGTH;
      }
    }
    /*
    Launched: Depedning on useBuffer flag, determines which buffer to fill
    Once full, queues full buffer flag for logging task to read and log appropraite buffer
    Flip flag to log next buffer and reset index
    */
    else {
      dataStruct *activeBuf = useBuffer1 ? dataBuffer1 : dataBuffer2;
      getData(&activeBuf[bufferIndex]);
      bufferIndex++;
      if (bufferIndex >= BUFFERLENGTH) {
        bool which = useBuffer1;
        xQueueSend(logQueue, &which, portMAX_DELAY);
        useBuffer1  = !useBuffer1;
        bufferIndex = 0;
      }
    }
  }
}


void LoggingTask(void *pvParameters) {
  /*
  Logging Task
  Loops indefinitely, waiting for a buffer full flag from the SensorTask
  When it receives a flag, it logs the corresponding buffer to SD card
  */
  bool whichBuffer;
  for (;;) {
    if (xQueueReceive(logQueue, &whichBuffer, portMAX_DELAY) == pdTRUE) {
      logBuffer(whichBuffer);
    }
  }
}

void compSetup(void) {
  /*
  IMU. BMP and Sd crad setup function
  Initialises I2C and SPI
  Then tries IMU before setting config
  Then tries BMP before setting config, checking both possible I2C addresses
  Then tries SD card, creating a new log file with incrementing number if log1.csv etc already exist
  */
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);

  if (!imu.begin_I2C()) {
    Serial.println("IMU: not found");
  } else {
    imu.setAccelDataRate(LSM6DS_RATE_833_HZ);
    imu.setAccelRange(LSM6DSO32_ACCEL_RANGE_32_G);
    imu.setGyroDataRate(LSM6DS_RATE_833_HZ);
    imu.setGyroRange(LSM6DS_GYRO_RANGE_2000_DPS);
    imu_connected = true;
    Serial.println("IMU: OK");
  }

  /*
  Tries both possible BMP280 addresses
  Sends messages depedning on success
  */
  bool bmpOk = initBmp(0x77);
  if (!bmpOk) { // 0x77 fails, try 0x76
    Serial.println("BMP: 0x77 not found, trying 0x76");
    bmpOk = initBmp(0x76);
  }
  if (!bmpOk) { // Both fail
    Serial.println("BMP: not found");
  } 
  else { // Success
    bmp_connected = true;
    Serial.print("BMP: OK on 0x"); Serial.println(bmpAddr, HEX);
  }

  if (!SD.begin(SPI_CS)) {
    Serial.println("SD: not found");
  } else {
    getNextLogFilename(logFilename);
    File f = SD.open(logFilename, FILE_WRITE);
    if (f) { // If opens, write header line and set flag
      f.println("Time_ms,Temp_C,Pressure_kPa,Altitude_m_rel,Accel_X,Accel_Y,Accel_Z,Gyro_X,Gyro_Y,Gyro_Z");
      f.close();
      SD_connected = true;
      Serial.print("SD: OK - "); Serial.println(logFilename);
    } else {
      Serial.println("SD: failed to open log file");
    }
  }
}

void BLESetup() {
  /*
  BLE setup function
  Initializes BLE device, server, service, and characteristics
  Sets callbacks for server and RX characteristic
  Starts advertising
  */
  NimBLEDevice::init("Altimeter");
  NimBLEDevice::setOwnAddrType(BLE_OWN_ADDR_PUBLIC);

  NimBLEServer* pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  NimBLEService* pService = pServer->createService(SERVICE_UUID);

  pTxChar = pService->createCharacteristic(TX_CHAR_UUID, NIMBLE_PROPERTY::NOTIFY);

  NimBLECharacteristic* pRxChar = pService->createCharacteristic(
      RX_CHAR_UUID,
      NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
  );
  pRxChar->setCallbacks(new RxCallbacks());

  NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->enableScanResponse(true);
  NimBLEDevice::startAdvertising(0);
  isAdvertising = true;
  Serial.println("BLE: advertising as 'Altimeter'");
}

void getNextLogFilename(char *name) {
  /*
  Gets next filename, if previous index exists
  Constructs temp name, and tests if it exists
  If it does, move on, if not set filename to temp and return
  */
  char temp[15];
  for (uint16_t i = 1; i <= 9999; i++) {
    snprintf(temp, sizeof(temp), "/log%d.csv", i);
    if (!SD.exists(temp)) {
      strcpy(name, temp);
      return;
    }
  }
}


static bool bmpPresent(uint8_t addr) {
  /* Checks device presence on the given I2C address */
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool initBmp(uint8_t addr) {
  /*
  Initializes BMP280 sensor with given I2C address
  If successful, sets config and update variable address
  */
  if (!bmp.begin(addr)) return false;
  bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                  Adafruit_BMP280::SAMPLING_X1,
                  Adafruit_BMP280::SAMPLING_X1,
                  Adafruit_BMP280::FILTER_OFF,
                  Adafruit_BMP280::STANDBY_MS_1);
  bmpAddr = addr;
  return true;
}

void checkBmp(void) {
  /* Checks if BMP280 sensor is still connected and attempts reconnection if lost */
  if (bmp_connected) { // Connection lost
    if (!bmpPresent(bmpAddr)) {
      char msg[32];
      snprintf(msg, sizeof(msg), "BMP: lost on 0x%02X", bmpAddr);
      Serial.println(msg);
      bleSend(msg);
      bmp_connected = false;
    }
  }

  if (!bmp_connected) { // No connection, try to find it
    uint8_t other = (bmpAddr == 0x77) ? 0x76 : 0x77; // Tries other address first
    if (bmpPresent(other) && initBmp(other)) { // Alternate address connection
      char msg[32];
      snprintf(msg, sizeof(msg), "BMP: found on 0x%02X", other);
      Serial.println(msg);
      bleSend(msg);
      bmp_connected = true;
    }
    else if (bmpPresent(bmpAddr) && initBmp(bmpAddr)) { // Original address reconnection
      char msg[32];
      snprintf(msg, sizeof(msg), "BMP: reconnected on 0x%02X", bmpAddr);
      Serial.println(msg);
      bleSend(msg);
      bmp_connected = true;
    }
  }
}

void bleSend(const char *msg) {
  /* Quick BLE Send function */
  if (deviceConnected && pTxChar) {
    pTxChar->setValue(msg);
    pTxChar->notify();
  }
}

void getData(dataStruct *data_buffer) {
  /*
  Fills the provided data buffer with the latest sensor readings
  If not launched, use time since start, otherwise time since launch
  If sensors not connected, fill with 0.0f, otherwise read from sensors
  */
  data_buffer->time = isLaunched ? (millis() - launchTime) : millis();
  if (!imu_connected) {
    data_buffer->ax = 0.0f;
    data_buffer->ay = 0.0f;
    data_buffer->az = 0.0f;
    data_buffer->gx = 0.0f;
    data_buffer->gy = 0.0f;
    data_buffer->gz = 0.0f;
  }
  else {
    sensors_event_t accel, gyro, temp_imu;
    imu.getEvent(&accel, &gyro, &temp_imu);
    data_buffer->ax = accel.acceleration.x;
    data_buffer->ay = accel.acceleration.y;
    data_buffer->az = accel.acceleration.z;
    data_buffer->gx = gyro.gyro.x;
    data_buffer->gy = gyro.gyro.y;
    data_buffer->gz = gyro.gyro.z;
  }

  if (!bmp_connected) {
    data_buffer->temp = 0.0f;
    data_buffer->pressure = 0.0f;
    data_buffer->altitude = 0.0f;
  }
  else {
    data_buffer->temp = bmp.readTemperature();
    data_buffer->pressure = bmp.readPressure() / 1000.0f;
    data_buffer->altitude = bmp.readAltitude(1013.25f) - launchAltitude;
  }
}

void logCircular(uint8_t index) {
  /*
  Logs the circular buffer to the SD card
  Starts logging from oldest entry (index+1) to newest (index), wrapping around the buffer
  */
  File f = SD.open(logFilename, FILE_APPEND);
  if (!f) return;
  char line[LINE_BUF_LEN];
  for (uint8_t i = 0; i < BUFFERLENGTH; i++) {
    /* Converts buffer entry to string */
    getBufferLine(line, dataBuffer1[(index + 1 + i) % BUFFERLENGTH]);
    f.println(line);
  }
  f.close();
}

void logBuffer(bool whichBuffer) {
  /* Logs the specified buffer to the SD card based on input flag */
  File f = SD.open(logFilename, FILE_APPEND);
  if (!f) return;
  char line[LINE_BUF_LEN];
  dataStruct *buf = whichBuffer ? dataBuffer1 : dataBuffer2;
  for (uint8_t i = 0; i < BUFFERLENGTH; i++) {
    getBufferLine(line, buf[i]);
    f.println(line);
  }
  f.close();
}

void getBufferLine(char *line, const dataStruct &d) {
  /* Converts a dataStruct entry to a CSV string */
  snprintf(line, LINE_BUF_LEN,
           "%lu,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f",
           d.time, d.temp, d.pressure, d.altitude,
           d.ax, d.ay, d.az, d.gx, d.gy, d.gz);
}