#pragma once
/**
 * Логгер «чёрный ящик»: журнал робота, переживающий обрыв питания.
 *
 * Цель — при внезапном отключении питания терять не больше последней секунды
 * записей, а не весь файл.
 *
 * Путь записи
 *   Вызов info()/debug()/error() не трогает диск: он формирует строку записи и
 *   кладёт её в очередь в памяти, поэтому поток робота никогда не ждёт флешку.
 *   Отдельный фоновый поток забирает накопившиеся записи пачкой и дописывает их
 *   в текущий файл одним системным вызовом write().
 *
 * Формат записи — одна запись на строку:
 *   <seq> <YYYY-MM-DD HH:MM:SS.mmm> [LEVEL] <текст> *<crc32, 8 hex-цифр>\n
 *   например:
 *   17 2026-09-24 10:27:04.935 [INFO] speed=42 *a1b2c3d4
 *   - seq — сквозной номер записи с момента запуска; пропуск в номерах
 *     показывает, что записи были потеряны;
 *   - crc32 — стандартный CRC-32 (zlib/IEEE) всего, что стоит до " *". Если
 *     питание пропало посреди записи, недописанная строка не пройдёт проверку
 *     и будет отброшена только она, а не весь файл;
 *   - переводы строк и обратные слеши в тексте экранируются (\n, \\), поэтому
 *     запись никогда не занимает больше одной строки.
 *
 * Сброс на диск
 *   write() кладёт данные только в кэш ОС, а при обрыве питания всё, что лежит
 *   в кэше, пропадает. Поэтому фоновый поток вызывает fdatasync() не реже чем
 *   раз в sync_interval_ms (по умолчанию раз в секунду). Записи ERROR
 *   сбрасываются сразу — они важнее всего.
 *
 * Файлы (сегменты)
 *   Журнал пишется только дозаписью (O_APPEND) — файлы никогда не
 *   переписываются. Он делится на сегменты по max_segment_bytes (2 МБ):
 *   000001.log, 000002.log, ... Заполненный сегмент закрывается и открывается
 *   следующий, так что повреждение одного файла не затрагивает остальные.
 *   После создания файла синхронизируется и каталог, иначе при обрыве питания
 *   может пропасть сама запись о файле. При перезапуске нумерация продолжается
 *   с последнего номера в каталоге: у Raspberry Pi нет RTC, и имена по времени
 *   после загрузки с несинхронизированными часами сортировались бы неверно.
 *   Когда все сегменты вместе больше max_total_bytes (1 ГБ), самые старые
 *   удаляются.
 *
 * Файловая система
 *   Флешка отформатирована в ext4, так как её журнал сохраняет структуру ФС
 *   целой при обрыве питания (FAT32/exFAT при этом ломаются). Содержимое
 *   файлов ext4 не защищает — за него отвечают fdatasync, CRC и сегменты.
 *
 * Куда пишет
 *   Каталог выбирает main.cpp: /mnt/blackbox, только если флешка там реально
 *   смонтирована, иначе ~/Documents/RobotControl с предупреждением в stderr —
 *   чтобы не заполнить SD-карту через пустую точку монтирования. --log-dir
 *   задаёт каталог явно.
 *
 * Чтение
 *   Кнопка Logs на пульте: робот отдаёт последние записи по порту 5005
 *   (systems/rpi/link/log_link.cpp), оставляя только записи с верным CRC.
 *   Без пульта файлы читаются как обычный текст (cat), но без проверки CRC.
 */

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

/** Настройки логгера. */
struct LoggerOptions {
    /**
     * Размер одного сегмента. 2 МБ: потеря сегмента — это потеря примерно
     * минуты журнала, и при этом каталог не зарастает тысячами файлов.
     */
    std::uint64_t max_segment_bytes = 2ull * 1024 * 1024;
    /** Сверх этого объёма удаляются самые старые сегменты. 0 — хранить всё. */
    std::uint64_t max_total_bytes = 1024ull * 1024 * 1024;
    /**
     * Насколько журнал может отставать от диска, в мс. Записи ERROR
     * сбрасываются сразу, независимо от этого значения.
     */
    int sync_interval_ms = 1000;
};

/** Асинхронный потокобезопасный логгер, устойчивый к обрыву питания. */
class Logger {
public:
    enum class Level { Info, Debug, Error };

    /**
     * Создаёт каталог при необходимости, открывает в нём новый сегмент и
     * запускает фоновый поток записи.
     * @param directory каталог журнала
     * @param options   размер сегментов, лимит объёма, период сброса на диск
     * @throws std::runtime_error если каталог или сегмент не удалось создать
     */
    explicit Logger(const std::filesystem::path& directory, LoggerOptions options = {});
    /** Дописывает всё, что осталось в очереди, сбрасывает на диск и закрывает файл. */
    ~Logger();

    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;

    /**
     * Записи уровней INFO, DEBUG и ERROR. Аргументы выводятся подряд через
     * operator<<, например: log.info("speed=", 42). Вызов не блокируется на
     * диске; ERROR дополнительно вызывает немедленный сброс на диск.
     */
    template <typename... Args>
    void info(Args&&... args) { log(Level::Info, std::forward<Args>(args)...); }
    template <typename... Args>
    void debug(Args&&... args) { log(Level::Debug, std::forward<Args>(args)...); }
    template <typename... Args>
    void error(Args&&... args) { log(Level::Error, std::forward<Args>(args)...); }

    /** Каталог, в который пишется журнал. */
    const std::filesystem::path& directory() const noexcept { return m_directory; }

    // Функции формата записи открыты, чтобы тесты и канал логов проверяли ровно
    // то, что пишет логгер.

    /** Стандартный CRC-32 (zlib/IEEE). */
    static std::uint32_t crc32(std::string_view data) noexcept;
    /**
     * Запечатывает запись: дописывает к телу " *<crc32>\n".
     * @param body строка записи без хвоста с CRC
     * @return готовая строка для записи в файл
     */
    static std::string sealRecord(std::string_view body);
    /**
     * Проверяет запись.
     * @param line строка без завершающего '\n'
     * @return true, если хвост " *<crc32>" есть и CRC совпадает
     */
    static bool verifyRecord(std::string_view line) noexcept;

private:
    /** Собирает текст из аргументов и ставит запись в очередь. */
    template <typename... Args>
    void log(Level level, Args&&... args) {
        std::ostringstream oss;
        (oss << ... << args);
        enqueue(level, oss.str());
    }

    /** Присваивает номер и время, экранирует, запечатывает CRC, кладёт в очередь. */
    void enqueue(Level level, const std::string& message);
    /** Фоновый поток: забирает очередь пачками, пишет и периодически сбрасывает на диск. */
    void writerLoop();
    /** Дописывает пачку в текущий сегмент, при переполнении открывает следующий. */
    void writeBatch(const std::string& data);
    /** fdatasync текущего сегмента. */
    void syncFile();
    /** Закрывает текущий сегмент, открывает следующий по номеру, синхронизирует каталог. */
    void openNextSegment();
    /** Сбрасывает на диск и закрывает текущий сегмент. */
    void closeSegment();
    /** Удаляет самые старые сегменты, пока общий объём больше max_total_bytes. */
    void pruneOldSegments();

    std::filesystem::path m_directory;
    LoggerOptions m_options;

    std::mutex m_mutex;
    std::condition_variable m_cv;
    std::string m_pending;          // запечатанные записи, ждущие фонового потока
    bool m_pending_urgent = false;  // в очереди есть ERROR: сбросить на диск сразу
    bool m_running = true;
    std::uint64_t m_next_seq = 0;

    // Принадлежит только фоновому потоку.
    int m_fd = -1;
    std::uint64_t m_segment_index = 0;
    std::uint64_t m_segment_bytes = 0;
    bool m_dirty = false;  // записано, но ещё не сброшено на диск
    std::chrono::steady_clock::time_point m_last_sync;

    std::thread m_thread;
};
