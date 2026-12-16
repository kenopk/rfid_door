// ============================================================================
// rfid_door / main.cpp
// Свой драйвер MFRC522 (RC522) по SPI на ESP32-C6 (ESP-IDF, C++).
//
// Что сделано:
//   Этап 1: сброс чипа, SPI, чтение и запись регистров, проверка значений по даташиту.
//   Этап 2: включение антенны (TxControlReg) и функция запроса карты mfrc522_reqa().
// Что дальше: чтение ответа карты (ATQA) из FIFO, антиколлизия и UID, база карт в NVS,
// затем мотор и датчик касания.
//
// Константы регистров, команд и битов лежат в commands.h (с комментариями к каждой).
// ============================================================================

#include <cstdio>                 // стандартный ввод/вывод C++ (printf и т.п.); сейчас напрямую не используется
#include "driver/spi_master.h"    // SPI-мастер ESP-IDF: spi_bus_config_t, spi_device_interface_config_t,
                                  // spi_transaction_t, spi_bus_initialize, spi_bus_add_device, spi_device_transmit
#include "driver/gpio.h"          // работа с пинами: gpio_reset_pin, gpio_set_direction, gpio_set_level
#include "esp_log.h"              // ESP_LOGI / ESP_LOGW: вывод текста в монитор с меткой и уровнем
#include "freertos/FreeRTOS.h"    // ядро FreeRTOS, нужно для vTaskDelay и pdMS_TO_TICKS
#include "freertos/task.h"        // сама функция vTaskDelay (пауза задачи)
#include "commands.h"             // наши константы MFRC522: номера регистров (MFRC522_REG_*),
                                  // коды команд (MFRC522_CMD_*), биты и маски, команда карты PICC_CMD_REQA.
                                  // Это макросы: препроцессор подставляет вместо имени число
                                  // (например MFRC522_REG_MODE -> 0x11)

// ---------------------------------------------------------------------------
// Пины ESP32-C6, к которым подключён модуль RC522.
// Все пины взяты из GPIO_NUM_xx (тип gpio_num_t), а не просто числом:
// так компилятор проверяет, что в функцию передан именно номер пина.
// ---------------------------------------------------------------------------
#define PIN_SCK   GPIO_NUM_6      // SCK  : тактовый сигнал SPI, его формирует ESP32 (мастер)
#define PIN_MOSI  GPIO_NUM_7      // MOSI : данные ESP32 -> RC522 (Master Out, Slave In)
#define PIN_MISO  GPIO_NUM_2      // MISO : данные RC522 -> ESP32 (Master In, Slave Out)
#define PIN_CS    GPIO_NUM_18     // CS/SS: выбор микросхемы. На плате модуля этот вывод подписан SDA.
                                  //        Низкий уровень = чип выбран, SPI-драйвер сам ставит его в 0
                                  //        на время обмена и возвращает в 1 после
#define PIN_RST   GPIO_NUM_3      // RST  : аппаратный сброс RC522, активный уровень низкий (0 = сброс)

static const char *TAG = "rc522"; // метка: печатается в мониторе перед каждой строкой ESP_LOGx,
                                  // по ней видно, какой модуль вывел сообщение
static spi_device_handle_t s_dev; // «ручка» устройства RC522 на шине SPI. Заполняется в
                                  // spi_bus_add_device() внутри mfrc522_init(), используется во всех
                                  // обменах. Пока init не вызван, читать и писать регистры нельзя.

// ---------------------------------------------------------------------------
// Прототипы (объявления) функций. Определения идут ниже в файле, а app_main
// стоит выше них, поэтому компилятору нужно сначала сообщить, что эти функции
// существуют и какие у них аргументы.
// ---------------------------------------------------------------------------
static void mfrc522_init(void);
static uint8_t mfrc522_read_reg(uint8_t reg);
static void mfrc522_write_reg(uint8_t reg, uint8_t val);
static void mfrc522_reset(void);
static void check_reg(const char *name, uint8_t reg, uint8_t expected);
static void mfrc522_set_bits(uint8_t reg, uint8_t mask);
static bool mfrc522_reqa(void);
static void mfrc522_anticoll_cl1(void);
// ============================================================================
// app_main: точка входа программы.
// Её вызывает главная задача FreeRTOS (в логе: "main_task: Calling app_main()").
// extern "C" нужен потому, что файл C++, а код запуска ESP-IDF написан на C и
// ищет функцию с именем ровно "app_main" (C++ без этого исказил бы имя).
// Когда функция доходит до конца, задача завершается ("Returned from app_main()").
// ============================================================================
extern "C" void app_main(void)
{
    // Сброс чипа пином RST, затем настройка шины SPI и добавление RC522 на шину.
    // После этой строки s_dev готов к работе.
    mfrc522_init();

    // Проверка чтения. Читаем регистры и сравниваем с тем, что даташит называет значениями
    // после сброса (reset value). Формат: имя для лога, номер регистра, ожидаемое число.
    // Эти четыре проверки должны идти ДО записи ниже: после записи значения уже изменены.
    check_reg("WaterLevelReg", MFRC522_REG_WATER_LEVEL, 0x08);  // регистр 0x0B: порог заполнения FIFO, после сброса 0x08
    check_reg("ModeReg",       MFRC522_REG_MODE, 0x3D);         // регистр 0x11: общие режимы приёма/передачи.
                                                                // По даташиту после сброса 0x3F, но наш чип читается как 0x3D
                                                                // (отличие в бите 1, поле CRCPreset), поэтому ждём 0x3D
    check_reg("TxModeReg",     MFRC522_REG_TX_MODE, 0x00);      // регистр 0x12: режим передачи, после сброса 0x00
    check_reg("TxControlReg",  MFRC522_REG_TX_CONTROL, 0x80);   // регистр 0x14: управление антенной (биты Tx1RFEn, Tx2RFEn),
                                                                // после сброса 0x80, то есть антенна выключена

    // Проверка записи: пишем число в регистр, затем читаем обратно.
    // ВНИМАНИЕ: сейчас в ModeReg уже лежит 0x3D, поэтому запись 0x3D ничего не меняет
    // и не доказывает, что запись работает (получится 0x3D и при неработающей записи).
    // Для настоящей проверки нужно записать другое число, например 0x3F, и ждать его же при чтении.
    mfrc522_write_reg(MFRC522_REG_MODE, 0x3D);                 // ModeReg = 0x3D (CRCPreset = 01, начальное значение CRC 0x6363)
    check_reg("ModeReg after write", MFRC522_REG_MODE, 0x3D);  // читаем обратно и сверяем с записанным

    // Включение антенны: set_bits читает TxControlReg (0x80), добавляет биты Tx1RFEn (0x01)
    // и Tx2RFEn (0x02) через ИЛИ и пишет обратно. Бит 7, оставшийся от сброса, не теряется.
    mfrc522_set_bits(MFRC522_REG_TX_CONTROL, MFRC522_TX1_RF_EN | MFRC522_TX2_RF_EN);
    // Ожидаем 0x83: 0x80 (после сброса) | 0x01 (Tx1RFEn) | 0x02 (Tx2RFEn). Это же доказывает, что запись работает:
    // регистр был 0x80, а стал 0x83.
    check_reg("TxControlReg after antenna on", MFRC522_REG_TX_CONTROL, 0x83);

while (1) {
    if (mfrc522_reqa()) {
        mfrc522_anticoll_cl1();
    }
    vTaskDelay(pdMS_TO_TICKS(500));
}
}

// ============================================================================
// mfrc522_read_reg: прочитать один регистр RC522.
// reg: номер регистра (0x00..0x3F). Возвращает прочитанный байт.
//
// Обмен по SPI всегда двухбайтовый:
//   MOSI (от ESP32): [адресный байт] [0x00-заглушка]
//   MISO (от RC522): [мусор]         [значение регистра]
// Пока ESP32 передаёт второй байт (заглушку), чип одновременно выдаёт значение
// регистра. Поэтому полезный ответ лежит во втором принятом байте, rx[1].
// ============================================================================
static uint8_t mfrc522_read_reg(uint8_t reg){
    // Адресный байт для чтения: [бит 7 = 1 (чтение)] [биты 6..1 = номер регистра] [бит 0 = 0].
    // (reg << 1) ставит номер в биты 6..1, | 0x80 включает бит 7 (чтение).
    // Приведение к uint8_t нужно, чтобы результат (int) уместился в байт без предупреждений.
    uint8_t tx[2] = { (uint8_t)((reg << 1) | 0x80), 0x00 };
    uint8_t rx[2] = { 0, 0 };  // сюда драйвер положит принятые байты

    spi_transaction_t t = {};  // описание одной SPI-транзакции; = {} обнуляет все поля
    t.length = 16;             // длина обмена в БИТАХ: 2 байта * 8 бит = 16
    t.tx_buffer = tx;          // откуда брать отправляемые байты
    t.rx_buffer = rx;          // куда класть принятые байты
    // Блокирующий вызов: функция возвращается, когда обмен закончен.
    // Драйвер сам опускает CS в начале и поднимает в конце. ESP_ERROR_CHECK при ошибке
    // (результат не ESP_OK) печатает сообщение и вызывает abort(): плата перезагрузится.
    ESP_ERROR_CHECK(spi_device_transmit(s_dev, &t));
    return rx[1];              // rx[0] мусор (пришёл во время отправки адреса), ответ чипа в rx[1]
}

// ============================================================================
// mfrc522_write_reg: записать байт val в регистр reg.
//   MOSI (от ESP32): [адресный байт] [значение]
// Ответ чипа нам не нужен, поэтому rx_buffer не задаём.
// ============================================================================
static void mfrc522_write_reg(uint8_t reg, uint8_t val){
    // Адресный байт для записи: бит 7 = 0 (запись), номер регистра в битах 6..1.
    // То есть просто reg << 1, без | 0x80. Вторым байтом идёт записываемое значение.
    uint8_t tx[2] = { (uint8_t)(reg << 1), val };
    spi_transaction_t t = {};
    t.length = 16;             // 2 байта * 8 бит
    t.tx_buffer = tx;          // отправляем [адрес][значение]
    ESP_ERROR_CHECK(spi_device_transmit(s_dev, &t));
}

// ============================================================================
// mfrc522_reset: аппаратный сброс RC522 пином RST.
// RST активен низким уровнем: 0 держит чип в сбросе, возврат в 1 запускает его.
// После сброса все регистры принимают значения по умолчанию.
// ============================================================================
static void mfrc522_reset(void){
    gpio_reset_pin(PIN_RST);                       // вернуть пин в исходное состояние обычного GPIO
    gpio_set_direction(PIN_RST, GPIO_MODE_OUTPUT); // сделать пин выходом; без этого gpio_set_level ничего не выставит на ножке
    gpio_set_level(PIN_RST, 0);                    // RST = 0: чип в сбросе
    vTaskDelay(pdMS_TO_TICKS(50));                 // ждать 50 мс (pdMS_TO_TICKS переводит миллисекунды в тики FreeRTOS)
    gpio_set_level(PIN_RST, 1);                    // RST = 1: чип выходит из сброса
    vTaskDelay(pdMS_TO_TICKS(50));                 // 50 мс запаса на запуск чипа до первого обмена по SPI
}

// ============================================================================
// mfrc522_init: сброс чипа и подготовка SPI.
// Порядок: 1) сброс RC522; 2) инициализация шины SPI (пины); 3) добавление
// устройства на шину (скорость, режим, CS). В конце готов дескриптор s_dev.
// ============================================================================
static void mfrc522_init(void){
    mfrc522_reset();

    // --- Шина SPI: какие пины используются ---
    spi_bus_config_t bus = {};     // все поля обнулены, заполняем только нужные
    bus.miso_io_num = PIN_MISO;
    bus.mosi_io_num = PIN_MOSI;
    bus.sclk_io_num = PIN_SCK;
    bus.quadwp_io_num = -1;        // -1 = пин не используется (нужен только для четырёхпроводного режима Quad SPI)
    bus.quadhd_io_num = -1;        // то же
    bus.max_transfer_sz = 0;       // максимальный размер обмена: 0 = значение по умолчанию (нам хватает, обмены по 2 байта)
    // SPI2_HOST: общий SPI-контроллер ESP32-C6 (на C6 именно он доступен пользователю).
    // SPI_DMA_CH_AUTO: драйвер сам выбирает канал DMA.
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));

    // --- Устройство на шине: параметры обмена именно с RC522 ---
    spi_device_interface_config_t dev_cfg = {};
    dev_cfg.clock_speed_hz = 1 * 1000 * 1000; // тактовая частота SCK: 1 МГц (RC522 допускает больше, 1 МГц с запасом для проводов)
    dev_cfg.mode = 0;                         // режим SPI 0: полярность и фаза такта (CPOL=0, CPHA=0), как у RC522
    dev_cfg.queue_size = 1;                   // длина очереди транзакций; 0 нельзя (драйвер вернёт ошибку), 1 достаточно, у нас по одному обмену
    dev_cfg.spics_io_num = PIN_CS;            // пин CS: драйвер сам управляет им вокруг каждого обмена
    // Регистрируем RC522 на шине; результат (дескриптор) сохраняем в s_dev.
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev_cfg, &s_dev));
}

// ============================================================================
// check_reg: прочитать регистр и сообщить в монитор, совпало ли с ожидаемым.
// name:     имя регистра для строки в логе (только для человека, чипу не передаётся)
// reg:      номер регистра, из которого читаем
// expected: число, с которым сравниваем прочитанное
// Функция ничего не записывает в регистр, только читает и печатает.
// ============================================================================
static void check_reg(const char *name, uint8_t reg, uint8_t expected){
    uint8_t val = mfrc522_read_reg(reg);   // читаем регистр по SPI
    if (val == expected) {
        // Совпало: уровень I (info). %s подставляет name; %02X печатает val в hex заглавными, минимум 2 цифры, с нулём слева.
        ESP_LOGI(TAG, "%s: 0x%02X OK", name, val);
    } else {
        // Не совпало: уровень W (warning), в мониторе выделяется цветом. Порядок аргументов
        // после строки формата должен совпадать с порядком подстановок: name, val, expected.
        ESP_LOGW(TAG, "%s: 0x%02X, ожидалось 0x%02X", name, val, expected);
    }
}

// ============================================================================
// mfrc522_set_bits: включить в регистре reg биты, отмеченные единицами в mask,
// не меняя остальные биты («прочитать - изменить - записать»).
// Пример: mfrc522_set_bits(MFRC522_REG_TX_CONTROL, MFRC522_TX1_RF_EN);
// Операция | (побитовое ИЛИ) включает биты маски и сохраняет остальные.
// ============================================================================
static void mfrc522_set_bits(uint8_t reg, uint8_t mask){
    uint8_t tmp = mfrc522_read_reg(reg);       // прочитать текущее значение регистра
    mfrc522_write_reg(reg, tmp | mask);       // записать его же, но с включёнными битами маски
}

// ============================================================================
// mfrc522_reqa: отправить карте запрос REQA и показать в мониторе, что получилось.
// REQA это короткий кадр из 7 бит (код PICC_CMD_REQA = 0x26, стандарт ISO/IEC 14443-3).
// Если карта в поле антенны, она отвечает двумя байтами (ответ ATQA), и они оказываются в FIFO.
// Антенна должна быть уже включена (TxControlReg).
//
// Порядок шагов важен: сначала подготовка, потом данные, потом формат кадра, потом запуск.
// ============================================================================
static bool mfrc522_reqa(void){
    mfrc522_write_reg(MFRC522_REG_COMMAND, MFRC522_CMD_IDLE);  // 1. остановить любую команду (Idle)
    mfrc522_write_reg(MFRC522_REG_COM_IRQ,    MFRC522_COM_IRQ_CLEAR_ALL);  // 2. сбросить все флаги прерываний (запись 0x7F)
    mfrc522_write_reg(MFRC522_REG_FIFO_LEVEL, MFRC522_FLUSH_BUFFER);  // 3. очистить FIFO (FlushBuffer, бит 7)
    mfrc522_write_reg(MFRC522_REG_FIFO_DATA,  PICC_CMD_REQA);  // 4. положить в FIFO байт REQA (0x26)
    mfrc522_write_reg(MFRC522_REG_BIT_FRAMING,MFRC522_TX_LAST_BITS_7);  // 5. TxLastBits = 7: последний (единственный) байт передать 7 битами
    mfrc522_write_reg(MFRC522_REG_COMMAND,    MFRC522_CMD_TRANSCEIVE);  // 6. команда Transceive: передать из FIFO, затем принимать ответ
    mfrc522_set_bits (MFRC522_REG_BIT_FRAMING,MFRC522_START_SEND);  // 7. StartSend: начать передачу (set_bits, чтобы не затереть TxLastBits)

    vTaskDelay(pdMS_TO_TICKS(50));                       // дать карте время ответить

    // 8. посмотреть, что получилось:
    //    ComIrq    : флаги (бит 5 = 0x20 приёмник получил данные, бит 4 = 0x10 команда завершена)
    //    Error     : 0x00 = ошибок нет
    //    FIFOLevel : сколько байт лежит в FIFO; 2 = карта ответила (ATQA), 0 = ответа нет
    uint8_t n = mfrc522_read_reg(MFRC522_REG_FIFO_LEVEL) & MFRC522_FIFO_LEVEL_MASK;   // сколько байт в FIFO (регистр и маска)
    if (n == 2) {
        uint8_t atqa0 = mfrc522_read_reg(MFRC522_REG_FIFO_DATA);    // 1-й байт из FIFO
        uint8_t atqa1 = mfrc522_read_reg(MFRC522_REG_FIFO_DATA);    // 2-й байт из FIFO
        ESP_LOGI(TAG, "ATQA = %02X %02X", atqa0, atqa1);
        return true;
    }else{
        ESP_LOGW(TAG, "нет ответа карты, FIFOLevel=%d", n);
        return false;
    }
    return n == 2;
}

static void mfrc522_anticoll_cl1(void){
    mfrc522_write_reg(MFRC522_REG_COMMAND,    MFRC522_CMD_IDLE);   // 1. Idle
    mfrc522_write_reg(MFRC522_REG_COM_IRQ,    MFRC522_COM_IRQ_CLEAR_ALL);   // 2. сбросить флаги
    mfrc522_write_reg(MFRC522_REG_FIFO_LEVEL, MFRC522_FLUSH_BUFFER);   // 3. очистить FIFO
    mfrc522_write_reg(MFRC522_REG_FIFO_DATA,  PICC_CMD_ANTICOLL_CL1);   // 4. 1-й байт: SEL (0x93)
    mfrc522_write_reg(MFRC522_REG_FIFO_DATA,  PICC_NVB_2_BYTES);   // 5. 2-й байт: NVB (0x20)
    mfrc522_write_reg(MFRC522_REG_BIT_FRAMING,MFRC522_TX_LAST_BITS_ALL);   // 6. TxLastBits = 0 (все 8 бит)
    mfrc522_write_reg(MFRC522_REG_COMMAND,    MFRC522_CMD_TRANSCEIVE);   // 7. Transceive
    mfrc522_set_bits (MFRC522_REG_BIT_FRAMING,MFRC522_START_SEND);   // 8. StartSend

    vTaskDelay(pdMS_TO_TICKS(50));

    uint8_t err = mfrc522_read_reg(MFRC522_REG_ERROR);       // ErrorReg (0x06)
    uint8_t n   = mfrc522_read_reg(MFRC522_REG_FIFO_LEVEL) & MFRC522_FIFO_LEVEL_MASK;     // 10. сколько байт в FIFO

    if(n==5){
        uint8_t uid[5];
        for(int i=0; i<5; i++){
            uid[i] = mfrc522_read_reg(MFRC522_REG_FIFO_DATA);
        }
        // ============================================================================
// rfid_door / main.cpp
// Свой драйвер MFRC522 (RC522) по SPI на ESP32-C6 (ESP-IDF, C++).
//
// Что сделано:
//   Этап 1: сброс чипа, SPI, чтение и запись регистров, проверка значений по даташиту.
//   Этап 2: включение антенны (TxControlReg) и функция запроса карты mfrc522_reqa().
// Что дальше: чтение ответа карты (ATQA) из FIFO, антиколлизия и UID, база карт в NVS,
// затем мотор и датчик касания.
//
// Константы регистров, команд и битов лежат в commands.h (с комментариями к каждой).
// ============================================================================

#include <cstdio>                 // стандартный ввод/вывод C++ (printf и т.п.); сейчас напрямую не используется
#include "driver/spi_master.h"    // SPI-мастер ESP-IDF: spi_bus_config_t, spi_device_interface_config_t,
                                  // spi_transaction_t, spi_bus_initialize, spi_bus_add_device, spi_device_transmit
#include "driver/gpio.h"          // работа с пинами: gpio_reset_pin, gpio_set_direction, gpio_set_level
#include "esp_log.h"              // ESP_LOGI / ESP_LOGW: вывод текста в монитор с меткой и уровнем
#include "freertos/FreeRTOS.h"    // ядро FreeRTOS, нужно для vTaskDelay и pdMS_TO_TICKS
#include "freertos/task.h"        // сама функция vTaskDelay (пауза задачи)
#include "commands.h"             // наши константы MFRC522: номера регистров (MFRC522_REG_*),
                                  // коды команд (MFRC522_CMD_*), биты и маски, команда карты PICC_CMD_REQA.
                                  // Это макросы: препроцессор подставляет вместо имени число
                                  // (например MFRC522_REG_MODE -> 0x11)

// ---------------------------------------------------------------------------
// Пины ESP32-C6, к которым подключён модуль RC522.
// Все пины взяты из GPIO_NUM_xx (тип gpio_num_t), а не просто числом:
// так компилятор проверяет, что в функцию передан именно номер пина.
// ---------------------------------------------------------------------------
#define PIN_SCK   GPIO_NUM_6      // SCK  : тактовый сигнал SPI, его формирует ESP32 (мастер)
#define PIN_MOSI  GPIO_NUM_7      // MOSI : данные ESP32 -> RC522 (Master Out, Slave In)
#define PIN_MISO  GPIO_NUM_2      // MISO : данные RC522 -> ESP32 (Master In, Slave Out)
#define PIN_CS    GPIO_NUM_18     // CS/SS: выбор микросхемы. На плате модуля этот вывод подписан SDA.
                                  //        Низкий уровень = чип выбран, SPI-драйвер сам ставит его в 0
                                  //        на время обмена и возвращает в 1 после
#define PIN_RST   GPIO_NUM_3      // RST  : аппаратный сброс RC522, активный уровень низкий (0 = сброс)

static const char *TAG = "rc522"; // метка: печатается в мониторе перед каждой строкой ESP_LOGx,
                                  // по ней видно, какой модуль вывел сообщение
static spi_device_handle_t s_dev; // «ручка» устройства RC522 на шине SPI. Заполняется в
                                  // spi_bus_add_device() внутри mfrc522_init(), используется во всех
                                  // обменах. Пока init не вызван, читать и писать регистры нельзя.

// ---------------------------------------------------------------------------
// Прототипы (объявления) функций. Определения идут ниже в файле, а app_main
// стоит выше них, поэтому компилятору нужно сначала сообщить, что эти функции
// существуют и какие у них аргументы.
// ---------------------------------------------------------------------------
static void mfrc522_init(void);
static uint8_t mfrc522_read_reg(uint8_t reg);
static void mfrc522_write_reg(uint8_t reg, uint8_t val);
static void mfrc522_reset(void);
static void check_reg(const char *name, uint8_t reg, uint8_t expected);
static void mfrc522_set_bits(uint8_t reg, uint8_t mask);
static bool mfrc522_reqa(void);
static void mfrc522_anticoll_cl1(void);
// ============================================================================
// app_main: точка входа программы.
// Её вызывает главная задача FreeRTOS (в логе: "main_task: Calling app_main()").
// extern "C" нужен потому, что файл C++, а код запуска ESP-IDF написан на C и
// ищет функцию с именем ровно "app_main" (C++ без этого исказил бы имя).
// Когда функция доходит до конца, задача завершается ("Returned from app_main()").
// ============================================================================
extern "C" void app_main(void)
{
    // Сброс чипа пином RST, затем настройка шины SPI и добавление RC522 на шину.
    // После этой строки s_dev готов к работе.
    mfrc522_init();

    // Проверка чтения. Читаем регистры и сравниваем с тем, что даташит называет значениями
    // после сброса (reset value). Формат: имя для лога, номер регистра, ожидаемое число.
    // Эти четыре проверки должны идти ДО записи ниже: после записи значения уже изменены.
    check_reg("WaterLevelReg", MFRC522_REG_WATER_LEVEL, 0x08);  // регистр 0x0B: порог заполнения FIFO, после сброса 0x08
    check_reg("ModeReg",       MFRC522_REG_MODE, 0x3D);         // регистр 0x11: общие режимы приёма/передачи.
                                                                // По даташиту после сброса 0x3F, но наш чип читается как 0x3D
                                                                // (отличие в бите 1, поле CRCPreset), поэтому ждём 0x3D
    check_reg("TxModeReg",     MFRC522_REG_TX_MODE, 0x00);      // регистр 0x12: режим передачи, после сброса 0x00
    check_reg("TxControlReg",  MFRC522_REG_TX_CONTROL, 0x80);   // регистр 0x14: управление антенной (биты Tx1RFEn, Tx2RFEn),
                                                                // после сброса 0x80, то есть антенна выключена

    // Проверка записи: пишем число в регистр, затем читаем обратно.
    // ВНИМАНИЕ: сейчас в ModeReg уже лежит 0x3D, поэтому запись 0x3D ничего не меняет
    // и не доказывает, что запись работает (получится 0x3D и при неработающей записи).
    // Для настоящей проверки нужно записать другое число, например 0x3F, и ждать его же при чтении.
    mfrc522_write_reg(MFRC522_REG_MODE, 0x3D);                 // ModeReg = 0x3D (CRCPreset = 01, начальное значение CRC 0x6363)
    check_reg("ModeReg after write", MFRC522_REG_MODE, 0x3D);  // читаем обратно и сверяем с записанным

    // Включение антенны: set_bits читает TxControlReg (0x80), добавляет биты Tx1RFEn (0x01)
    // и Tx2RFEn (0x02) через ИЛИ и пишет обратно. Бит 7, оставшийся от сброса, не теряется.
    mfrc522_set_bits(MFRC522_REG_TX_CONTROL, MFRC522_TX1_RF_EN | MFRC522_TX2_RF_EN);
    // Ожидаем 0x83: 0x80 (после сброса) | 0x01 (Tx1RFEn) | 0x02 (Tx2RFEn). Это же доказывает, что запись работает:
    // регистр был 0x80, а стал 0x83.
    check_reg("TxControlReg after antenna on", MFRC522_REG_TX_CONTROL, 0x83);

    while (1) {
        if (mfrc522_reqa()) {
            mfrc522_anticoll_cl1();
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// ============================================================================
// mfrc522_read_reg: прочитать один регистр RC522.
// reg: номер регистра (0x00..0x3F). Возвращает прочитанный байт.
//
// Обмен по SPI всегда двухбайтовый:
//   MOSI (от ESP32): [адресный байт] [0x00-заглушка]
//   MISO (от RC522): [мусор]         [значение регистра]
// Пока ESP32 передаёт второй байт (заглушку), чип одновременно выдаёт значение
// регистра. Поэтому полезный ответ лежит во втором принятом байте, rx[1].
// ============================================================================
static uint8_t mfrc522_read_reg(uint8_t reg){
    // Адресный байт для чтения: [бит 7 = 1 (чтение)] [биты 6..1 = номер регистра] [бит 0 = 0].
    // (reg << 1) ставит номер в биты 6..1, | 0x80 включает бит 7 (чтение).
    // Приведение к uint8_t нужно, чтобы результат (int) уместился в байт без предупреждений.
    uint8_t tx[2] = { (uint8_t)((reg << 1) | 0x80), 0x00 };
    uint8_t rx[2] = { 0, 0 };  // сюда драйвер положит принятые байты

    spi_transaction_t t = {};  // описание одной SPI-транзакции; = {} обнуляет все поля
    t.length = 16;             // длина обмена в БИТАХ: 2 байта * 8 бит = 16
    t.tx_buffer = tx;          // откуда брать отправляемые байты
    t.rx_buffer = rx;          // куда класть принятые байты
    // Блокирующий вызов: функция возвращается, когда обмен закончен.
    // Драйвер сам опускает CS в начале и поднимает в конце. ESP_ERROR_CHECK при ошибке
    // (результат не ESP_OK) печатает сообщение и вызывает abort(): плата перезагрузится.
    ESP_ERROR_CHECK(spi_device_transmit(s_dev, &t));
    return rx[1];              // rx[0] мусор (пришёл во время отправки адреса), ответ чипа в rx[1]
}

// ============================================================================
// mfrc522_write_reg: записать байт val в регистр reg.
//   MOSI (от ESP32): [адресный байт] [значение]
// Ответ чипа нам не нужен, поэтому rx_buffer не задаём.
// ============================================================================
static void mfrc522_write_reg(uint8_t reg, uint8_t val){
    // Адресный байт для записи: бит 7 = 0 (запись), номер регистра в битах 6..1.
    // То есть просто reg << 1, без | 0x80. Вторым байтом идёт записываемое значение.
    uint8_t tx[2] = { (uint8_t)(reg << 1), val };
    spi_transaction_t t = {};
    t.length = 16;             // 2 байта * 8 бит
    t.tx_buffer = tx;          // отправляем [адрес][значение]
    ESP_ERROR_CHECK(spi_device_transmit(s_dev, &t));
}

// ============================================================================
// mfrc522_reset: аппаратный сброс RC522 пином RST.
// RST активен низким уровнем: 0 держит чип в сбросе, возврат в 1 запускает его.
// После сброса все регистры принимают значения по умолчанию.
// ============================================================================
static void mfrc522_reset(void){
    gpio_reset_pin(PIN_RST);                       // вернуть пин в исходное состояние обычного GPIO
    gpio_set_direction(PIN_RST, GPIO_MODE_OUTPUT); // сделать пин выходом; без этого gpio_set_level ничего не выставит на ножке
    gpio_set_level(PIN_RST, 0);                    // RST = 0: чип в сбросе
    vTaskDelay(pdMS_TO_TICKS(50));                 // ждать 50 мс (pdMS_TO_TICKS переводит миллисекунды в тики FreeRTOS)
    gpio_set_level(PIN_RST, 1);                    // RST = 1: чип выходит из сброса
    vTaskDelay(pdMS_TO_TICKS(50));                 // 50 мс запаса на запуск чипа до первого обмена по SPI
}

// ============================================================================
// mfrc522_init: сброс чипа и подготовка SPI.
// Порядок: 1) сброс RC522; 2) инициализация шины SPI (пины); 3) добавление
// устройства на шину (скорость, режим, CS). В конце готов дескриптор s_dev.
// ============================================================================
static void mfrc522_init(void){
    mfrc522_reset();

    // --- Шина SPI: какие пины используются ---
    spi_bus_config_t bus = {};     // все поля обнулены, заполняем только нужные
    bus.miso_io_num = PIN_MISO;
    bus.mosi_io_num = PIN_MOSI;
    bus.sclk_io_num = PIN_SCK;
    bus.quadwp_io_num = -1;        // -1 = пин не используется (нужен только для четырёхпроводного режима Quad SPI)
    bus.quadhd_io_num = -1;        // то же
    bus.max_transfer_sz = 0;       // максимальный размер обмена: 0 = значение по умолчанию (нам хватает, обмены по 2 байта)
    // SPI2_HOST: общий SPI-контроллер ESP32-C6 (на C6 именно он доступен пользователю).
    // SPI_DMA_CH_AUTO: драйвер сам выбирает канал DMA.
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));

    // --- Устройство на шине: параметры обмена именно с RC522 ---
    spi_device_interface_config_t dev_cfg = {};
    dev_cfg.clock_speed_hz = 1 * 1000 * 1000; // тактовая частота SCK: 1 МГц (RC522 допускает больше, 1 МГц с запасом для проводов)
    dev_cfg.mode = 0;                         // режим SPI 0: полярность и фаза такта (CPOL=0, CPHA=0), как у RC522
    dev_cfg.queue_size = 1;                   // длина очереди транзакций; 0 нельзя (драйвер вернёт ошибку), 1 достаточно, у нас по одному обмену
    dev_cfg.spics_io_num = PIN_CS;            // пин CS: драйвер сам управляет им вокруг каждого обмена
    // Регистрируем RC522 на шине; результат (дескриптор) сохраняем в s_dev.
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev_cfg, &s_dev));
}

// ============================================================================
// check_reg: прочитать регистр и сообщить в монитор, совпало ли с ожидаемым.
// name:     имя регистра для строки в логе (только для человека, чипу не передаётся)
// reg:      номер регистра, из которого читаем
// expected: число, с которым сравниваем прочитанное
// Функция ничего не записывает в регистр, только читает и печатает.
// ============================================================================
static void check_reg(const char *name, uint8_t reg, uint8_t expected){
    uint8_t val = mfrc522_read_reg(reg);   // читаем регистр по SPI
    if (val == expected) {
        // Совпало: уровень I (info). %s подставляет name; %02X печатает val в hex заглавными, минимум 2 цифры, с нулём слева.
        ESP_LOGI(TAG, "%s: 0x%02X OK", name, val);
    } else {
        // Не совпало: уровень W (warning), в мониторе выделяется цветом. Порядок аргументов
        // после строки формата должен совпадать с порядком подстановок: name, val, expected.
        ESP_LOGW(TAG, "%s: 0x%02X, ожидалось 0x%02X", name, val, expected);
    }
}

// ============================================================================
// mfrc522_set_bits: включить в регистре reg биты, отмеченные единицами в mask,
// не меняя остальные биты («прочитать - изменить - записать»).
// Пример: mfrc522_set_bits(MFRC522_REG_TX_CONTROL, MFRC522_TX1_RF_EN);
// Операция | (побитовое ИЛИ) включает биты маски и сохраняет остальные.
// ============================================================================
static void mfrc522_set_bits(uint8_t reg, uint8_t mask){
    uint8_t tmp = mfrc522_read_reg(reg);       // прочитать текущее значение регистра
    mfrc522_write_reg(reg, tmp | mask);       // записать его же, но с включёнными битами маски
}

// ============================================================================
// mfrc522_reqa: отправить карте запрос REQA и показать в мониторе, что получилось.
// REQA это короткий кадр из 7 бит (код PICC_CMD_REQA = 0x26, стандарт ISO/IEC 14443-3).
// Если карта в поле антенны, она отвечает двумя байтами (ответ ATQA), и они оказываются в FIFO.
// Антенна должна быть уже включена (TxControlReg).
//
// Порядок шагов важен: сначала подготовка, потом данные, потом формат кадра, потом запуск.
// ============================================================================
static bool mfrc522_reqa(void){
    mfrc522_write_reg(MFRC522_REG_COMMAND, MFRC522_CMD_IDLE);  // 1. остановить любую команду (Idle)
    mfrc522_write_reg(MFRC522_REG_COM_IRQ,    MFRC522_COM_IRQ_CLEAR_ALL);  // 2. сбросить все флаги прерываний (запись 0x7F)
    mfrc522_write_reg(MFRC522_REG_FIFO_LEVEL, MFRC522_FLUSH_BUFFER);  // 3. очистить FIFO (FlushBuffer, бит 7)
    mfrc522_write_reg(MFRC522_REG_FIFO_DATA,  PICC_CMD_REQA);  // 4. положить в FIFO байт REQA (0x26)
    mfrc522_write_reg(MFRC522_REG_BIT_FRAMING,MFRC522_TX_LAST_BITS_7);  // 5. TxLastBits = 7: последний (единственный) байт передать 7 битами
    mfrc522_write_reg(MFRC522_REG_COMMAND,    MFRC522_CMD_TRANSCEIVE);  // 6. команда Transceive: передать из FIFO, затем принимать ответ
    mfrc522_set_bits (MFRC522_REG_BIT_FRAMING,MFRC522_START_SEND);  // 7. StartSend: начать передачу (set_bits, чтобы не затереть TxLastBits)

    vTaskDelay(pdMS_TO_TICKS(50));                       // дать карте время ответить

    // 8. посмотреть, что получилось:
    //    ComIrq    : флаги (бит 5 = 0x20 приёмник получил данные, бит 4 = 0x10 команда завершена)
    //    Error     : 0x00 = ошибок нет
    //    FIFOLevel : сколько байт лежит в FIFO; 2 = карта ответила (ATQA), 0 = ответа нет
    uint8_t n = mfrc522_read_reg(MFRC522_REG_FIFO_LEVEL) & MFRC522_FIFO_LEVEL_MASK;   // сколько байт в FIFO (регистр и маска)
    if (n == 2) {
        uint8_t atqa0 = mfrc522_read_reg(MFRC522_REG_FIFO_DATA);    // 1-й байт из FIFO
        uint8_t atqa1 = mfrc522_read_reg(MFRC522_REG_FIFO_DATA);    // 2-й байт из FIFO
        ESP_LOGI(TAG, "ATQA = %02X %02X", atqa0, atqa1);
        return true;
    }else{
        ESP_LOGW(TAG, "нет ответа карты, FIFOLevel=%d", n);
        return false;
    }
    return n == 2;
}

static void mfrc522_anticoll_cl1(void){
    mfrc522_write_reg(MFRC522_REG_COMMAND,    MFRC522_CMD_IDLE);   // 1. Idle
    mfrc522_write_reg(MFRC522_REG_COM_IRQ,    MFRC522_COM_IRQ_CLEAR_ALL);   // 2. сбросить флаги
    mfrc522_write_reg(MFRC522_REG_FIFO_LEVEL, MFRC522_FLUSH_BUFFER);   // 3. очистить FIFO
    mfrc522_write_reg(MFRC522_REG_FIFO_DATA,  PICC_CMD_ANTICOLL_CL1);   // 4. 1-й байт: SEL (0x93)
    mfrc522_write_reg(MFRC522_REG_FIFO_DATA,  PICC_NVB_2_BYTES);   // 5. 2-й байт: NVB (0x20)
    mfrc522_write_reg(MFRC522_REG_BIT_FRAMING,MFRC522_TX_LAST_BITS_ALL);   // 6. TxLastBits = 0 (все 8 бит)
    mfrc522_write_reg(MFRC522_REG_COMMAND,    MFRC522_CMD_TRANSCEIVE);   // 7. Transceive
    mfrc522_set_bits (MFRC522_REG_BIT_FRAMING,MFRC522_START_SEND);   // 8. StartSend

    vTaskDelay(pdMS_TO_TICKS(50));

    uint8_t err = mfrc522_read_reg(MFRC522_REG_ERROR);       // ErrorReg (0x06)
    uint8_t n   = mfrc522_read_reg(MFRC522_REG_FIFO_LEVEL) & MFRC522_FIFO_LEVEL_MASK;     // 10. сколько байт в FIFO

    if (n == 5) {
        uint8_t uid[5];
        for (int i = 0; i < 5; i++) {
            uid[i] = mfrc522_read_reg(MFRC522_REG_FIFO_DATA);
        }

        uint8_t bcc = uid[0] ^ uid[1] ^ uid[2] ^ uid[3];   // XOR четырёх байт UID
        if (bcc == uid[4]) {
            ESP_LOGI(TAG, "UID = %02X %02X %02X %02X, BCC OK", uid[0], uid[1], uid[2], uid[3]);
        } else {
            ESP_LOGW(TAG, "BCC не совпал: посчитано %02X, пришло %02X", bcc, uid[4]);
        }
    } else {
        ESP_LOGW(TAG, "антиколлизия: FIFOLevel=%d Error=0x%02X", n, err);
    }
}
