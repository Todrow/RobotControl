#pragma once

// Настройки робота. Суффикс имени указывает единицу измерения.
namespace tuning {

namespace footprint {
inline constexpr float front_m = 0.065f;                    // От лидара до передней кромки.
inline constexpr float back_m = 0.135f;                     // От лидара до задней кромки.
inline constexpr float half_width_m = 0.114f;               // От лидара до боковой кромки.
}

namespace lidar {
inline constexpr char device[] = "";                        // Порт лидара, пусто для автопоиска.
inline constexpr float front_offset_deg = 0.0f;             // Угол направления вперёд.
inline constexpr bool mirror_angle = false;                 // Инверсия углов сканирования.
inline constexpr int period_ms = 100;                       // Период публикации скана.
inline constexpr int max_age_ms = 250;                      // Допустимый возраст скана.
inline constexpr int sector_range_mm = 1500;                // Предел дальности для секторов.
inline constexpr int scan_min_range_mm = 30;                // Минимальная дальность полного скана.
inline constexpr int scan_max_range_mm = 12000;             // Максимальная дальность полного скана.
inline constexpr int min_covered_bins = 4;                  // Минимум угловых интервалов в секторе.
inline constexpr int comm_timeout_ms = 2000;                // Время ожидания ответа лидара.
inline constexpr int max_read_failures = 20;                // Лимит ошибок до переподключения.
inline constexpr float simulated_track_m = 0.20f;           // Колея в симуляции.
}

namespace safety {
inline constexpr bool enforce_lidar = true;                 // Блокировать движение по лидару.
inline constexpr int stop_clearance_mm = 100;               // Нижняя граница зазора от корпуса.
inline constexpr float red_base_mm = 100.0f;                // Базовый красный порог от корпуса.
inline constexpr float red_max_mm = 700.0f;                 // Потолок красного порога.
inline constexpr float yellow_margin_mm = 80.0f;            // Ширина жёлтой зоны.
inline constexpr float fixed_red_mm = 250.0f;               // Красный порог статической проверки.
inline constexpr float fixed_yellow_mm = 300.0f;            // Жёлтый порог статической проверки.
inline constexpr float lookahead_s = 0.40f;                 // Запас времени на реакцию.
inline constexpr float reaction_margin_s = 0.15f;           // Добавка к предельному возрасту скана.
inline constexpr float max_speed_mm_s = 500.0f;             // Скорость при полной мощности.
inline constexpr float deceleration_mm_s2 = 600.0f;         // Минимальное тормозное замедление.
inline constexpr float pivot_clearance_mm = 18.0f;          // Зазор при развороте на месте.
inline constexpr float pivot_speed_margin_mm = 22.0f;       // Добавка при полной мощности разворота.
inline constexpr float pivot_step_rad = 0.035f;             // Шаг проверки геометрии разворота.
inline constexpr float closing_smoothing = 0.4f;            // Вес свежей скорости сближения.
inline constexpr float min_closing_interval_s = 0.005f;     // Минимальный интервал для оценки сближения.
inline constexpr float max_closing_interval_s = 1.5f;       // Максимальный интервал для оценки сближения.
inline constexpr int sonar_stop_mm = 100;                   // Порог остановки по сонару.
inline constexpr int sonar_max_age_ms = 250;                // Допустимый возраст показания сонара.
}

namespace map {
inline constexpr int cells = 400;                           // Число клеток по стороне карты.
inline constexpr float resolution_m = 0.10f;                // Размер одной клетки.
inline constexpr int occupied_at = 12;                      // Оценка, с которой клетка занята.
inline constexpr int free_at = -12;                         // Оценка, с которой клетка свободна.
inline constexpr int hit_delta = 12;                        // Прибавка за попадание луча.
inline constexpr int miss_delta = -6;                       // Изменение за проход луча.
}

namespace slam {
inline constexpr bool enabled = true;                       // Включить построение карты.
inline constexpr int min_points = 60;                       // Минимум точек в скане.
inline constexpr float min_score = 0.22f;                   // Порог качества сопоставления.
inline constexpr float search_radius_m = 0.60f;             // Радиус поиска по координатам.
inline constexpr float search_radius_deg = 60.0f;           // Радиус поиска по курсу.
inline constexpr float max_translation_speed_mps = 0.0f;    // Лимит смещения по скорости, 0 отключает.
inline constexpr float hardware_speed_factor = 1.5f;        // Множитель лимита при реальном приводе.
inline constexpr int coarse_factor = 4;                     // Шаг укрупнения сетки для поиска.
inline constexpr int field_peak = 255;                      // Вес клетки стены.
inline constexpr int field_near = 150;                      // Вес ближайшего кольца вокруг стены.
inline constexpr int field_far = 60;                        // Вес дальнего кольца вокруг стены.
inline constexpr float blur_m = 0.10f;                      // Радиус сглаживания поля совпадений.
inline constexpr int min_matched_points = 25;               // Минимум совпавших точек.
inline constexpr unsigned overlap_divisor = 4;              // Минимальная доля совпадений, 1/N.
inline constexpr float translation_penalty_per_m = 0.07f;   // Штраф за смещение при поиске.
inline constexpr float heading_penalty_per_rad = 0.15f;     // Штраф за отклонение от курса IMU.
inline constexpr float max_heading_penalty = 0.06f;         // Потолок штрафа за курс.
inline constexpr float max_surface_step_m = 0.25f;          // Допустимый скачок между точками стены.
inline constexpr int max_interpolated_beams = 8;            // Лимит лучей между соседними замерами.
inline constexpr float max_interpolated_gap_deg = 3.0f;     // Допустимый угол между этими лучами.
inline constexpr float coarse_angle_step_deg = 6.0f;        // Угловой шаг грубого поиска.
inline constexpr float medium_angle_step_deg = 2.0f;        // Угловой шаг среднего поиска.
inline constexpr float fine_angle_step_deg = 0.5f;          // Угловой шаг точного поиска.
inline constexpr int medium_radius_cells = 4;               // Радиус среднего поиска в клетках.
inline constexpr int medium_angle_steps = 3;                // Радиус среднего поиска в угловых шагах.
inline constexpr int fine_steps_per_cell = 4;               // Число точных шагов на клетку.
inline constexpr int fine_radius_steps = 3;                 // Радиус точного поиска по позиции.
inline constexpr int fine_angle_steps = 3;                  // Радиус точного поиска по углу.
inline constexpr float min_scan_range_m = 0.03f;            // Нижняя граница дальности для SLAM.
inline constexpr float max_scan_range_m = 12.01f;           // Верхняя граница дальности для SLAM.
inline constexpr float max_heading_disagreement_deg = 20.0f; // Допуск расхождения с курсом IMU.
inline constexpr int max_heading_gap_ms = 700;              // Допустимый интервал между курсами IMU.
inline constexpr int tracking_max_age_ms = 500;             // Допустимый возраст позы для SLAM.
}

namespace planner {
inline constexpr float robot_radius_m = 0.174f;             // Начальный радиус корпуса до разбора флагов.
inline constexpr float obstacle_margin_m = 0.10f;           // Минимальный запас при планировании.
inline constexpr int inflation_extra_cells = 1;             // Добавка к красному порогу на дискретизацию.
inline constexpr float unknown_extra = 1.0f;                // Наценка за движение по неизвестным клеткам.
inline constexpr int goal_search_cells = 12;                // Радиус поиска свободной клетки у цели.
inline constexpr float goal_tolerance_m = 0.25f;            // Допуск прибытия к цели.
inline constexpr int replan_period_ms = 700;                // Период перестроения маршрута.
inline constexpr int min_replan_period_ms = 200;            // Минимальный интервал перестроения.
inline constexpr float lookahead_m = 0.35f;                 // Дальность опережения по маршруту.
inline constexpr float turn_in_place_deg = 35.0f;           // Угол перехода к развороту на месте.
inline constexpr float arc_turn_deg = 10.0f;                // Угол перехода к движению по дуге.
}

namespace explore {
inline constexpr float max_travel_m = 20.0f;                // Максимальная длина пути к кандидату.
inline constexpr float distance_decay_m = 3.0f;             // Масштаб штрафа за длину пути.
inline constexpr float turn_penalty = 0.6f;                 // Штраф за угол поворота к цели.
inline constexpr int goal_timeout_ms = 25000;               // Время до отказа от цели.
inline constexpr float min_revealed_area_m2 = 0.06f;        // Минимум новой площади у цели.
inline constexpr float revealed_cap_area_m2 = 0.75f;        // Предел новой площади для оценки цели.
inline constexpr float min_goal_travel_factor = 3.0f;       // Минимальный путь в долях допуска цели.
inline constexpr float goal_progress_ratio = 0.5f;          // Остаток пути для проверки прогресса.
}

namespace autonomy {
inline constexpr float speed = 0.31f;                       // Мощность автономного движения, доля от полной.
inline constexpr int cycle_ms = 50;                         // Период обновления команды.
inline constexpr int pose_max_age_ms = 500;                 // Допустимый возраст позы для движения.
inline constexpr bool stop_and_scan = true;                 // Чередовать движение со сканированием на месте.
inline constexpr int turn_pulse_ms = 65;                    // Длительность импульса разворота.
inline constexpr int drive_pulse_ms = 400;                  // Длительность импульса движения.
inline constexpr int clean_scans = 3;                       // Число принятых сканов перед движением.
inline constexpr int min_settle_ms = 250;                   // Минимальная пауза после движения.
inline constexpr int max_settle_ms = 1500;                  // Максимальная пауза после движения.
}

namespace inspection {
inline constexpr float distance_m = 0.50f;                  // Дистанция выезда на замер.
inline constexpr float home_tolerance_m = 0.08f;            // Допуск возврата к точке старта.
inline constexpr int min_outbound_s = 20;                   // Минимальное время на выезд.
inline constexpr int outbound_s_per_m = 25;                 // Время выезда на метр.
inline constexpr int settle_s = 1;                          // Пауза перед замером.
inline constexpr int measurement_s = 5;                     // Лимит ожидания замера.
inline constexpr int min_mission_s = 90;                    // Минимальный лимит времени миссии.
inline constexpr int mission_margin_s = 25;                 // Запас времени сверх пути туда и обратно.
inline constexpr int turn_margin_mm = 35;                   // Дополнительный зазор перед разворотом.
inline constexpr int start_settle_ms = 400;                 // Пауза перед началом выезда.
inline constexpr int manual_settle_ms = 500;                // Пауза перед ручным замером.
inline constexpr int manual_hold_ms = 1000;                 // Длительность остановки для ручного замера.
inline constexpr int manual_timeout_ms = 1000;              // Лимит ожидания ручного замера.
inline constexpr float home_heading_rad = 0.15f;            // Допуск конечного курса.
inline constexpr float pivot_rad = 0.3f;                    // Угол перехода к развороту на месте.
inline constexpr float arc_rad = 0.10f;                     // Угол перехода к движению по дуге.
inline constexpr bool simulate_light = false;               // Имитировать измерение света.
}

namespace return_route {
inline constexpr float record_distance_m = 0.08f;           // Шаг записи по расстоянию.
inline constexpr float record_angle_rad = 0.15f;            // Шаг записи по углу.
inline constexpr unsigned max_poses = 8192;                 // Лимит записанных поз.
inline constexpr float point_tolerance_m = 0.07f;           // Допуск прохождения точки.
inline constexpr float heading_tolerance_rad = 0.20f;       // Допуск курса в точке.
inline constexpr float pivot_rad = 0.55f;                   // Угол перехода к развороту на месте.
inline constexpr float arc_rad = 0.12f;                     // Угол перехода к движению по дуге.
}

namespace drive {
inline constexpr bool enabled = false;                      // Включить привод по UART.
inline constexpr char device[] = "/dev/serial0";            // Порт UART привода.
inline constexpr bool imu_telemetry = false;                // Читать IMU по UART привода.
inline constexpr float diagonal_inner_factor = 0.5f;        // Доля мощности внутреннего колеса на дуге.
inline constexpr int write_timeout_ms = 100;                // Тайм-аут записи команды привода.
}

namespace servo {
inline constexpr bool enabled = false;                      // Включить сервоприводы камеры.
inline constexpr char pwm_chip[] = "";                      // Путь к PWM, пусто для автопоиска.
inline constexpr int pitch_channel = 0;                     // Канал наклона камеры.
inline constexpr int yaw_channel = 1;                       // Канал поворота камеры.
inline constexpr int min_us = 500;                          // Нижний импульс по умолчанию.
inline constexpr int center_us = 1500;                      // Нейтральный импульс.
inline constexpr int max_us = 2500;                         // Верхний импульс по умолчанию.
inline constexpr bool inverted = false;                     // Инверсия движения оси.
}

namespace control {
inline constexpr int accept_poll_ms = 200;                  // Период ожидания подключения оператора.
inline constexpr int autonomous_poll_ms = 20;               // Период опроса в автономном режиме.
inline constexpr int receive_timeout_ms = 500;              // Тайм-аут чтения команды.
inline constexpr int manual_max_age_ms = 75;                // Допустимый возраст ручной команды.
inline constexpr int autonomy_max_age_ms = 400;             // Допустимый возраст автономной команды.
inline constexpr int video_grace_s = 15;                    // Пауза перед отключением видео.
inline constexpr float teleop_log_delta = 0.001f;           // Минимальное изменение команды для записи в лог.
}

namespace recovery {
inline constexpr int pause_ms = 1000;                       // Пауза перед откатом.
inline constexpr int reverse_ms = 300;                      // Длительность отката.
inline constexpr float reverse_speed = 0.20f;               // Мощность отката, доля от полной.
inline constexpr int heartbeat_ms = 50;                     // Период проверки отката.
}

namespace imu {
inline constexpr unsigned max_gap_ms = 120;                 // Разрыв, после которого начинается новый ряд IMU.
inline constexpr int max_age_ms = 200;                      // Допустимый возраст данных IMU.
inline constexpr int history_s = 2;                         // Длительность истории курсов.
inline constexpr int bias_settle_s = 1;                     // Пауза перед уточнением смещения гироскопа.
inline constexpr double fused_max_rate_deg_s = 500.0;       // Допустимая скорость изменения готового курса.
inline constexpr double fused_jump_margin_rad = 0.1;        // Запас на скачок готового курса.
inline constexpr double bias_stationary_rate_deg_s = 3.0;   // Порог покоя для поправки гироскопа.
inline constexpr double bias_time_s = 2.0;                  // Постоянная времени поправки гироскопа.
inline constexpr float magnetic_reference_ut = 0.0f;        // Опорное поле, 0 отключает поправку по магнитометру.
inline constexpr double magnetic_min_horizontal_ratio = 0.15; // Минимальная горизонтальная доля поля.
inline constexpr double magnetic_strength_tolerance = 0.2;  // Допуск напряжённости поля.
inline constexpr double magnetic_heading_tolerance_deg = 20.0; // Допуск курса магнитометра.
inline constexpr double magnetic_max_step_s = 0.1;          // Максимальный шаг магнитной поправки.
inline constexpr double magnetic_time_s = 4.0;              // Постоянная времени магнитной поправки.
inline constexpr double magnetic_max_rate_deg_s = 2.0;      // Предел скорости магнитной поправки.
}

namespace server {
inline constexpr int camera_index = 0;                      // Индекс камеры.
inline constexpr int video_width_px = 1280;                 // Ширина кадра.
inline constexpr int video_height_px = 720;                 // Высота кадра.
inline constexpr int video_fps = 30;                        // Частота кадров.
inline constexpr int video_bitrate_bps = 4000000;           // Битрейт видео.
inline constexpr int camera_poll_ms = 100;                  // Период проверки камеры.
inline constexpr int camera_retry_s = 3;                    // Пауза перед повторным запуском камеры.
inline constexpr int map_port = 5004;                       // TCP-порт карты и команд автономности.
inline constexpr int map_period_ms = 500;                   // Период отправки карты.
inline constexpr int log_max_mb = 1024;                     // Лимит размера журналов, 0 отключает удаление.
}

}  // namespace tuning
