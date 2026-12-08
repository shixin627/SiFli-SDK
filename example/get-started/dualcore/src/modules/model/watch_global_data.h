#ifndef __watch_GLOBAL_DATA_H__
#define __watch_GLOBAL_DATA_H__

#ifdef __cplusplus
extern "C"
{
#endif
#include <stdint.h>
#include <stdbool.h>
#include "share_prefs.h"
#include "watch_sys_service.h"
#include "bsp_board.h"
#include <rtconfig.h> /* APP_WATCH_LITE_OS picks VERSION_MAJOR */

#ifdef APP_WATCH_LITE_OS
/* lite OS 大版本號 = 0,一眼分得出 lite 與完整版(founder 2026-12-05)。
 * project/hcpu/update_info.py 依 build 的 rtconfig.h 選這兩行之一。 */
#define VERSION_MAJOR 0
#else
#define VERSION_MAJOR 1
#endif
#define VERSION_MINOR 1
#define VERSION_REVISION 193
#define VERSION_DEV 1

#define MAX_GESTURE_SAMPLES 76
#define GESTURE_TAP_TIME_STEP 35
#define GESTURE_RELEASE_TIME_STEP 35

#define FEATURE_NUM 7

#define BYTES_PER_SAMPLE                                                       \
    (6 * 2 + 6 + 2 +                                                           \
     2) // 6軸，每軸2字節 + timestamp 6字節(UINT32 + UINT16 ) + ppg_data 2字節 + fsr_adc_value 2字節

/* Feature and buffer size definitions */
#define BLE_G_SENSOR_SAMPLE_AMOUNT (SAMPLE_SIZE) /* sample count */
#if USE_FFT_FILTER
    #define BYTES_PER_FEATURE (2)
    #define BLE_G_SENSOR_BUF_SIZE                                              \
        ((FEATURE_NUM + 1) * BYTES_PER_FEATURE * SAMPLE_SIZE)
#else
    #define BLE_G_SENSOR_BUF_SIZE (BYTES_PER_SAMPLE * MAX_RAWDATA_TIME_STEP)
    extern uint8_t gsensorSamplesBuffer[BLE_G_SENSOR_BUF_SIZE];
#endif

#define USER_ID_LENGTH (28)

    enum sys_power_status
    {
        SYS_POWER_STATUS_ON = 0,
        SYS_POWER_STATUS_SLEEP = 1,
        SYS_POWER_STATUS_OFF = 2,
    };

    typedef struct
    {
        float x;
        float y;
        float z;
    } Vector3;

    typedef struct
    {
        uint32_t wait_start_time;
        bool gesture_started;
        bool gesture_ended;
        int gesture_sample_count;
        float waveform[MAX_RAWDATA_TIME_STEP][FEATURE_NUM];
        uint32_t timestamp_s[MAX_RAWDATA_TIME_STEP];
        uint16_t timestamp_ms[MAX_RAWDATA_TIME_STEP];
        uint16_t ppg_data[MAX_RAWDATA_TIME_STEP];
        uint16_t fsr_adc_value[MAX_RAWDATA_TIME_STEP];
        bool on_pressed[MAX_RAWDATA_TIME_STEP];
    } gesture_dataset_t;

    typedef struct
    {
        float w;
        float x;
        float y;
        float z;
    } Quaternion;

    typedef struct
    {
        float roll;
        float pitch;
        float yaw;
    } euler_angle_t;

    typedef enum
    {
        UnknownTool,
        WeatherTool,
        CalendarQueryTool,
        CalendarCreateTool,
        CreateNoteTool,
        WebPageTool,
        WebSearchTool,
        RagTool,
        FinanceTool,
        CurrencyConversionTool,
        ImageAnalyzeTool,
        HintTool,
    } LangchainToolKey;

#define MAX_ALARM_NUM (3) // support 3 alarm now

    extern uint8_t heart_series_buf[60];
    extern uint8_t heart_rate_result_buf[80];

    typedef struct
    {
        uint32_t seconds : 6;
        uint32_t minute : 6;
        uint32_t hours : 5;
        uint32_t day : 5;
        uint32_t month : 4;
        uint32_t year : 6;
    } time_bit_field_type_t;

    typedef union
    {
        uint32_t data;
        time_bit_field_type_t time;
    } time_union_t;

    typedef struct
    {
        uint64_t day_repeat_flag : 7;
        uint64_t reserved : 4;
        uint64_t id : 3;
        uint64_t minute : 6;
        uint64_t hour : 5;
        uint64_t day : 5;
        uint64_t month : 4;
        uint64_t year : 6;
    } alarm_clock_bit_field_type_t;

    typedef union
    {
        uint64_t data;
        alarm_clock_bit_field_type_t alarm;
    } T_ALARM;

    typedef enum
    {
        TGET_UP = 0x00,
        TSLEEP = 0x01,
        TDEEP_SLEEP = 0x02,
        TNOT_WEAR = 0x03,
    } T_SLEEP_STATUS;

    typedef enum
    {
        NoCharge = 0,     /* Show not connect to plugs*/
        InCharging,       /* Device connect to the plugs*/
        ChargingComplete, /* Show charging complete & still connect to plugs*/
    } T_CHARGE_STATUS;

    typedef struct
    {
        uint32_t reserve : 5;
        uint32_t gender : 1; // 0-female, 1-male
        uint32_t age : 7;
        uint32_t height : 9;  // Q1, cm
        uint32_t weight : 10; // Q1, kg
    } usr_prof_t;

    typedef union
    {
        uint32_t data;
        usr_prof_t bit_field;
    } userprofile_union_t;

    typedef struct
    {
        uint8_t user_id[32];
        userprofile_union_t user_profile;
    } T_USER_DATA;

    typedef struct
    {
        volatile uint16_t year;   // 2000+
        volatile uint8_t month;   // 0-11
        volatile uint8_t day;     // 0-30
        volatile uint8_t seconds; // 0-59
        volatile uint8_t minutes; // 0-59
        volatile uint8_t hour;    // 0-23
        volatile uint8_t weekday; // 0-6
    } T_UTC_TIME;

    typedef union
    {
        uint32_t data;
        struct
        {
            uint32_t stopwatch_sw : 1;
            uint32_t stopwatch_st : 1;
            uint32_t findPhone_sw : 1;
            uint32_t findPhone_st : 1;
            uint32_t lockScreen_sw : 1;
            uint32_t lockScreen_st : 1;
            uint32_t realtimeHR_sw : 1;
            uint32_t realtimeHR_st : 1;
        } status;
    } Hidden_FunC_t;

    /**
     * @brief Structure to hold global pedometer data
     */
    typedef struct
    {
        volatile uint16_t quarter_steps;
        volatile uint32_t quarter_distance;
        volatile uint32_t quarter_calories;

        volatile uint32_t global_steps;
        volatile uint32_t global_distance;
        volatile uint32_t global_calories;

        volatile uint32_t daily_step_target;
        volatile uint16_t daily_sleep_target;
    } T_PEDO_DATA;

    /**
     * @brief Structure to hold storage addresses
     */
    typedef struct
    {
        volatile uint32_t p_read_addr;  /**< @brief Read address pointer */
        volatile uint32_t p_write_addr; /**< @brief Write address pointer */
    } T_STORAGE_ADDR;

    /**
     * @brief Structure to hold sleep data
     */
    typedef struct
    {
        uint8_t sleep_data_month; /**< @brief Month of sleep data */
        uint8_t sleep_data_day;   /**< @brief Day of sleep data */
        uint8_t sleep_data_hour;  /**< @brief Hour of sleep data */

        uint8_t stamp_counts; /**< @brief Count of timestamps */

        uint32_t prev_sleep_stamp; /**< @brief Previous sleep timestamp */

        uint16_t light_sleep_time; /**< @brief Duration of light sleep */
        uint16_t deep_sleep_time;  /**< @brief Duration of deep sleep */
        uint16_t wake_up_time;     /**< @brief Wake up time */

        uint16_t light_sleep_time_18_1; /**< @brief Duration of light sleep from
                                           18:00 to 01:00 */
        uint16_t deep_sleep_time_18_1;  /**< @brief Duration of deep sleep from
                                           18:00 to 01:00 */
        uint16_t
            wake_up_time_18_1; /**< @brief Wake up time from 18:00 to 01:00 */

        uint16_t light_sleep_time_1_5; /**< @brief Duration of light sleep from
                                          01:00 to 05:00 */
        uint16_t deep_sleep_time_1_5;  /**< @brief Duration of deep sleep from
                                          01:00 to 05:00 */
        uint16_t
            wake_up_time_1_5; /**< @brief Wake up time from 01:00 to 05:00 */

        uint16_t light_sleep_time_5_10; /**< @brief Duration of light sleep from
                                           05:00 to 10:00 */
        uint16_t deep_sleep_time_5_10;  /**< @brief Duration of deep sleep from
                                           05:00 to 10:00 */
        uint16_t
            wake_up_time_5_10; /**< @brief Wake up time from 05:00 to 10:00 */

        uint16_t
            light_sleep_time_wake_to_10;     /**< @brief Duration of light sleep
                                                from wake up time to 10:00 */
        uint16_t deep_sleep_time_wake_to_10; /**< @brief Duration of deep sleep
                                                from wake up time to 10:00 */
        uint16_t wake_up_time_wake_to_10; /**< @brief Wake up time from wake up
                                             time to 10:00 */

        uint8_t invalid_sleep_data; /**< @brief Flag to disable data change
                                       after this point */

        uint8_t first_wake_up_after_5; /**< @brief Flag to indicate the first
                                          wake up after 05:00 */
    } T_SLEEP_DATA;

    /** @brief BBPRO HCI LINK connection states*/
    typedef enum
    {
        BBPRO_HCI_LINK_STATE_DISCONNECTED, //!< Disconnected.
        BBPRO_HCI_LINK_STATE_CONNECTING,   //!< Connecting.
        BBPRO_HCI_LINK_STATE_CONNECTED,    //!< Connected.
        BBPRO_HCI_LINK_STATE_DISCONNECTING //!< Disconnecting.
    } T_BBPRO_LINK_STATE;

    /**
     * @brief Device state Event type
     */
    typedef enum
    {
        APP_STATE_OFF = 0x00,
        APP_STATE_PAIRING = 0x01,
        APP_STATE_STANDBY = 0x02,
        APP_STATE_CONNECTED = 0x03,
        APP_STANDBY_WITH_LINK_BACK = 0x04,
        APP_CONNECTED_WITH_LINK_BACK = 0x05,
        APP_STATE_RESERVED = 0x06,
    } EVENT_DEVICE_STATE;

    typedef struct
    {
        volatile bool paired_flag;
        volatile uint8_t paired_num;
        volatile uint8_t newest_addr[8];
    } T_BBPRO_PAIRED_INFO;

    /* ADR-0008 § E8: account device registry persisted to flash.
       Reboot keeps device id + default actions ONLY; per-device status is
       RAM (SkaiWatchSys.device_status), reset to off (0) on boot until the
       primary re-syncs. Flash is a cache; cloud-via-primary is the truth. */
#define MAX_SYNCED_DEVICES 8
#define SYNCED_DEVICE_ID_LEN 40        /* UUID v4 (36) + null + pad */
#define MAX_DEFAULT_ACTIONS 12
#define DEFAULT_ACTION_LEN 32
#define SYNCED_DEVICE_NAME_LEN 40      /* display name (RAM only, re-synced on connect) */
/* version/crc are vestigial: the registry is no longer persisted to flash —
   it is RAM-only and re-synced from the phone on every connect (see the device
   registry note in watch_global_data.c). The fields stay only to avoid churning
   this struct's layout, which is referenced across the UI / communicate paths. */
#define DEVICE_REGISTRY_VERSION 2

    /* Per-action category — drives the device-list item icon. Keep in lockstep
       with the dart side's "type" int in the actions batch. */
    typedef enum
    {
        DEV_ACTION_TYPE_INSTRUCTION = 0, /* instruction_icon */
        DEV_ACTION_TYPE_APPLICATION = 1, /* application_icon */
        DEV_ACTION_TYPE_FOLDER      = 2, /* folder_icon */
        DEV_ACTION_TYPE_AI          = 3, /* img_logo */
    } DEV_ACTION_TYPE;

    typedef struct
    {
        char id[SYNCED_DEVICE_ID_LEN];                                 /* account device_id (UUID) — key */
        char default_actions[MAX_DEFAULT_ACTIONS][DEFAULT_ACTION_LEN];  /* default Skaibar actions */
        uint8_t default_action_types[MAX_DEFAULT_ACTIONS];              /* DEV_ACTION_TYPE per action (icon) */
        uint8_t default_action_count;
    } T_SYNCED_DEVICE;

    typedef struct
    {
        uint8_t version;                              /* = DEVICE_REGISTRY_VERSION */
        uint8_t count;                                /* devices in use [0, MAX_SYNCED_DEVICES] */
        T_SYNCED_DEVICE devices[MAX_SYNCED_DEVICES];
        uint32_t crc;                                 /* CRC32 over {version,count,devices} */
    } T_DEVICE_REGISTRY;

    // TODO: replace with ble sible struct
    /** @defgroup Gap_Msg_Exported_Types GAP Msg Exported Types
     * @{
     */
    /** @brief  Device State.*/
    typedef struct
    {
        uint8_t gap_init_state : 1;    //!< @ref GAP_INIT_STATE
        uint8_t gap_adv_sub_state : 1; //!< @ref GAP_ADV_SUB_STATE
        uint8_t gap_adv_state : 2;     //!< @ref GAP_ADV_STATE
        uint8_t gap_scan_state : 2;    //!< @ref GAP_SCAN_STATE
        uint8_t gap_conn_state : 2;    //!< @ref GAP_CONN_STATE
    } T_GAP_DEV_STATE;

    /** @brief GAP connection states*/
    typedef enum
    {
        GAP_CONN_STATE_DISCONNECTED, //!< Disconnected.
        GAP_CONN_STATE_CONNECTING,   //!< Connecting.
        GAP_CONN_STATE_CONNECTED,    //!< Connected.
        GAP_CONN_STATE_DISCONNECTING //!< Disconnecting.
    } T_GAP_CONN_STATE;

    /* SkaiWatchSys flag bit field */
    typedef struct
    {
        uint64_t low_power_flag : 1;
        uint64_t power_off_flag : 1;
        uint64_t is_paired : 1;
        uint64_t device_had_logged : 1;
        uint64_t algorithm_started : 1;
        uint64_t daily_target_achieved : 1;
        uint64_t phone_camera_status : 1;
        uint64_t lift_switch_status : 1;
        uint64_t auto_sync_enable : 1;
        uint64_t pedo_detect_enable : 1;
        uint64_t hrs_detect_onetime : 1;
        uint64_t heart_sample_by_phone : 1;
        uint64_t bp_sample_by_phone : 1;
        uint64_t bond_state : 1;
        uint64_t is_calling_action_alive : 1;
        uint64_t is_calling_ring_start : 1;
        uint64_t hour_format : 1;
        uint64_t distance_unit : 1;
        uint64_t bps_hidden : 1;
        uint64_t bps_detecting : 1;
        uint64_t bps_timeout : 1;
        uint64_t twist_switch_status : 1;
        uint64_t hr_sensor_state : 1;
        uint64_t alarm_snooze_status : 1;
        uint64_t sleep_detect_enable : 1;
        uint64_t system_lock_screen : 1;
        uint64_t device_lock_screen : 1;
        uint64_t headset_pair_button : 1;
        uint64_t headset_pair_handler : 1;
        uint64_t headset_pair_state : 1;
        uint64_t restore_factory : 1;
        uint64_t is_calling_action_accept : 1;
        uint64_t is_wearing : 1;
        uint64_t stopwatch_status : 1;
        uint64_t countdown_status : 1;
        uint64_t findphone_status : 1;
        uint64_t incoming_call_ready_accept : 1;
        uint64_t countdown_popopen : 1;
        uint64_t debug_mode : 1;
        uint64_t mouse_press_mode : 1; /* 0: pressure<4700=move & <2800=click; 1: always-move & pressure<4700=click */
        /* 1: BYPASS the wear-detection (contact) algorithm (forced worn).
         * 0 = run it, and 0 is the DEFAULT (founder 2026-09-10: detection on by
         * default again). Same bit position as the 2026-09-03 wear_detect_on,
         * with the meaning inverted on purpose, so every blob saved while the
         * default was OFF now reads as ON without a migration. A watch whose
         * user had explicitly switched detection ON under the old meaning
         * reads as bypass once and needs one toggle. */
        uint64_t wear_detect_off : 1;
        uint64_t hr_continuous : 1;    /* 1: run HR the Exercise-app way (PPG held on, algo never re-inits) instead of bg_hr bursts — diagnostic */
        /* 1: emit the health DIAGNOSTIC streams — KEY_HR_WINDOW_DUMP (0x16),
           KEY_HR_WINDOW_RAW (0x17), KEY_HR_BURST_SUMMARY (0x18) and
           KEY_SLEEP_DIAG (0x13). DEFAULT 0. They cost ~2.2 MB/day on the link
           and no phone code reads the CSVs they land in (2026-08-31 audit), so
           they are parked behind a runtime switch rather than deleted: the wire
           formats and senders all stay, and flipping this bit brings them back
           with no OTA. Does NOT touch the product stream (0x10 curve sample,
           0x11 gap marker, 0x03 sleep summary), which is always on. */
        uint64_t hr_diag : 1;
        uint64_t reserved : 21;
    } T_FLAG_FIELD;

    /*Do not disturb mode configuration */
    typedef union
    {
        uint32_t data;
        struct
        {
            uint32_t end_min : 6;
            uint32_t end_hour : 5;
            uint32_t start_min : 6;
            uint32_t start_hour : 5;
            uint32_t status : 1;
            uint32_t DNDM_start : 1;
            uint32_t reserve : 8;
        } config;
    } T_DND_MODE;

    typedef union
    {
        uint32_t data;
        struct
        {
            uint32_t switch_call_msg : 1;
            uint32_t switch_qq_msg : 1;
            uint32_t switch_wechat_msg : 1;
            uint32_t switch_shortmessage_msg : 1;
            uint32_t switch_line_msg : 1;
            uint32_t switch_twitter_msg : 1;
            uint32_t switch_facebook_msg : 1;
            uint32_t switch_facebookmessage_msg : 1;
            uint32_t switch_wahtapp_msg : 1;
            uint32_t switch_linkedin_msg : 1;
            uint32_t switch_instagram_msg : 1;
            uint32_t switch_skype_msg : 1;
            uint32_t switch_viber_msg : 1;
            uint32_t switch_kakaotalk_msg : 1;
            uint32_t switch_vkontakte_msg : 1;
            uint32_t switch_mail_msg : 1;
            uint32_t switch_calendar_msg : 1;
            uint32_t switch_appfacetime_msg : 1;
            uint32_t switch_tim_msg : 1;
            uint32_t switch_gmail_msg : 1;
            uint32_t switch_dingtalk_msg : 1;
            uint32_t switch_workwechat_msg : 1;
            uint32_t switch_aplus_msg : 1;
            uint32_t switch_link_msg : 1;
            uint32_t switch_beike_msg : 1;
            uint32_t switch_lianjia_msg : 1;
            uint32_t msg_reserved : 6;
        } bit;
    } T_MSG_SWITCH;

    typedef struct
    {
        volatile uint8_t cur_msg_counts;
        volatile uint8_t max_msg_counts;
        volatile uint8_t single_package_len;
        volatile uint8_t reserved;
        volatile uint32_t p_read_start_addr;
        volatile uint32_t p_write_start_addr;
    } T_MSG_DATA_CONFIG;

    typedef enum
    {
        CLOCK_1ST_MENU,
        CLOCK_2ND_MENU,
        CLOCK_3RD_MENU,
        CLOCK_4TH_MENU,
        CLOCK_5TH_MENU,
        CLOCK_6TH_MENU,
        CLOCK_7TH_MENU,
        CLOCK_8TH_MENU,
        CLOCK_MAX_MENU,
    } T_CLOCK_MENU_TYPE;

    /// @brief watch system type, the symbol "o" mark the data need to be stored
    /// in flash
    /// @param
    typedef struct
    {
        volatile T_FLAG_FIELD flag_field; // o
        volatile T_MSG_SWITCH msg_switch; // o
        volatile uint8_t battery_level_value;
        volatile uint8_t hrs_detect_period;
        volatile uint8_t hrs_start_up_mode;
        volatile uint8_t heart_rate_bpm;
        volatile uint8_t phone_os_version;  // o
        volatile uint8_t alarm_num;         // o
        volatile uint8_t oled_display_time; // o
        volatile uint8_t language;          // o
        volatile uint8_t clock_screen_num;  // o
        volatile uint8_t watch_restart_num; // o
        volatile uint8_t clock_widget_num;  // o
        volatile uint32_t calendar_sync_time;
        volatile uint32_t weather_sync_time;
        volatile uint8_t weather_moment_count;
        volatile uint8_t ota_progress;
        volatile uint8_t brightness; // o
        volatile uint16_t battery_vol_value;
        volatile uint32_t SecondCountRTC;
        volatile uint32_t pre_hcpu_wakeup_tick;

        volatile T_SLEEP_STATUS watch_sleep_status;
        volatile T_CHARGE_STATUS charger_status;
        volatile T_PEDO_DATA gPedoData;  // o
        volatile T_DND_MODE DNDMode;     // o
        T_ALARM alarms[MAX_ALARM_NUM];   // o
        volatile T_USER_DATA user_data;  // o
        volatile T_UTC_TIME Global_Time; // o
        volatile T_MSG_DATA_CONFIG msg_data_config;

        volatile T_SLEEP_DATA sleep_data_show; // o
        volatile T_BBPRO_LINK_STATE bbpro_hci_link_status;
        volatile EVENT_DEVICE_STATE bbpro_device_status; // 315/320
        volatile T_BBPRO_PAIRED_INFO paired_info;
        T_DEVICE_REGISTRY device_registry;                       // o (ADR-0008 E8: id + default actions)
        volatile uint8_t device_status[MAX_SYNCED_DEVICES];      // RAM only — reset to off (0) on boot
        char device_name[MAX_SYNCED_DEVICES][SYNCED_DEVICE_NAME_LEN]; // RAM only (ADR-0008 E7: UI label)
        volatile T_GAP_DEV_STATE gap_dev_state;   /**< GAP device state */
        volatile T_GAP_CONN_STATE gap_conn_state; /**< GAP connection state */
        volatile T_CLOCK_MENU_TYPE clock_status;  // o
        bool connected_to_phone;
        uint8_t watch_conn_id;
        uint16_t conn_interval;
        uint16_t conn_latency;
        uint16_t conn_superv_tout;
        uint16_t watch_mtu;
        uint8_t notification_number;
        uint8_t notelist_number;
        watch_sys_minute_activity_t activity;
        uint8_t font_size;
        watch_sys_heath_info_t health_info_today;
        watch_sys_sleep_state_t sleep_state;
        uint8_t wakeup_reson;
        uint8_t reboot_reason;
        uint8_t sys_power_status;
        bool idle_state;
        bool motion_control_lock;
        bool quick_open_app;
        bool display_half_brightness;
    }
#ifdef BSP_USING_PC_SIMULATOR
    SkaiWatchSysType_t;
#else
__attribute__((packed)) SkaiWatchSysType_t;
#endif

    typedef enum
    {
        SENSOR_TYPE_ACCELEROMETER,
        SENSOR_TYPE_STEP_COUNTER,
        SENSOR_TYPE_WAKE_GESTURE,
        SENSOR_TYPE_PICK_UP_GESTURE,
        SENSOR_TYPE_POSE_6DOF,
        SENSOR_TYPE_HEART_RATE,
        SENSOR_TYPE_PPG,
        SENSOR_TYPE_MIC,
    } SENSOR_TYPE;

    typedef struct
    {
        uint8_t type;
        uint8_t status;
        uint8_t thread_safe; // 0: not safe, 1: safe
    } sensor_subscription_t;

    // Define an enum for message parts
    typedef enum
    {
        MESSAGE_PART_START,
        MESSAGE_PART_MIDDLE,
        MESSAGE_PART_END
    } MESSAGE_PART;

    typedef struct
    {
        MESSAGE_PART header; // 0: start, 1: middle, 2: end
        uint8_t *p_msg_value;
        uint16_t length;
    } MSG_DATA_PAYLOAD;

    typedef struct
    {
        uint8_t header; // sentence index
        uint8_t *p_msg_value;
        uint16_t length;
    } VOICE_RECOGNITION_PAYLOAD;

    typedef struct
    {
        char app_id[16];
        char intent[32];
        void *param;
    } AppIntent;

    typedef enum
    {
        WATCH_PREFS_KEY_FLAG_FIELD,
        WATCH_PREFS_KEY_MSG_SWITCH,
        WATCH_PREFS_KEY_PHONE_OS_VERSION,
        WATCH_PREFS_KEY_OLED_DISPLAY_TIME,
        WATCH_PREFS_KEY_LANGUAGE,
        WATCH_PREFS_KEY_CLOCK_SCREEN_NUM,
        WATCH_PREFS_KEY_BACKLIGHT_PERCENT,
        WATCH_PREFS_KEY_PEDODATA,
        WATCH_PREFS_KEY_DNDMODE,
        WATCH_PREFS_KEY_USER_DATA,
        WATCH_PREFS_KEY_GLOBAL_TIME,
        WATCH_PREFS_KEY_SLEEP_DATA_SHOW,
        WATCH_PREFS_KEY_CLOCK_STATUS,
        WATCH_PREFS_KEY_GESTURE_THRESHOLD,
        WATCH_PREFS_KEY_DISMISSED_NOTIFICATIONS, /* bloc_notification ring */
        WATCH_PREFS_KEY_BATTERY_SOC, /* last known battery %, see below */
        WATCH_PREFS_KEY_AI_PROVIDERS, /* bound AI platforms, see watch_ai_providers_get */
        WATCH_PREFS_KEY_INPUT_PREFS,  /* pointer/scroll feel, see watch_input_prefs_get */
        WATCH_PREFS_NUM_KEYS, // This is used to get the number of fields in the
                              // enum
    } watch_prefs_key;

    extern void store_watch_prefs(watch_prefs_key key);

    /// @brief watch preferences type based on the data in SkaiWatchSysType_t
    /// which need to be stored in flash
    typedef struct
    {
        share_prefs_t *pref;
        void (*read_flag_field)(share_prefs_t *pref);
        void (*write_flag_field)(share_prefs_t *pref);
        void (*read_msg_switch)(share_prefs_t *pref);
        void (*write_msg_switch)(share_prefs_t *pref);
        void (*read_phone_os_version)(share_prefs_t *pref);
        void (*write_phone_os_version)(share_prefs_t *pref);
        void (*read_oled_display_time)(share_prefs_t *pref);
        void (*write_oled_display_time)(share_prefs_t *pref);
        void (*read_language)(share_prefs_t *pref);
        void (*write_language)(share_prefs_t *pref);
        void (*read_clock_screen_num)(share_prefs_t *pref);
        void (*write_clock_screen_num)(share_prefs_t *pref);
        void (*read_brightness)(share_prefs_t *pref);
        void (*write_brightness)(share_prefs_t *pref);
        void (*read_restart_num)(share_prefs_t *pref);
        void (*reset_restart_num)(share_prefs_t *pref);
        void (*read_clock_widget_num)(share_prefs_t *pref);
        void (*write_clock_widget_num)(share_prefs_t *pref);
        void (*read_pedo_data)(share_prefs_t *pref);
        void (*write_pedo_data)(share_prefs_t *pref);
        void (*read_dnd_mode)(share_prefs_t *pref);
        void (*write_dnd_mode)(share_prefs_t *pref);
        void (*read_user_data)(share_prefs_t *pref);
        void (*write_user_data)(share_prefs_t *pref);
        void (*read_global_time)(share_prefs_t *pref);
        void (*write_global_time)(share_prefs_t *pref);
        void (*read_sleep_data)(share_prefs_t *pref);
        void (*write_sleep_data)(share_prefs_t *pref);
        void (*read_clock_status)(share_prefs_t *pref);
        void (*write_clock_status)(share_prefs_t *pref);
        void (*read_gesture_threshold)(share_prefs_t *pref);
        void (*write_gesture_threshold)(share_prefs_t *pref);
        /* Alarm list — persisted as a single block so reboot restores both
           the count and per-slot T_ALARM bit-packed payload. */
        void (*read_alarms)(share_prefs_t *pref);
        void (*write_alarms)(share_prefs_t *pref);
        /* Dismissed-notification ring — see bloc_notification.h. Read here
           so we share the single fdb_kvdb_init on the "watch" prefs (which
           takes >8 s on first NAND boot — owning our own open at
           INIT_APP_EXPORT trips WDT1). Written only on OTA reboot. */
        void (*read_dismissed_notifications)(share_prefs_t *pref);
        void (*write_dismissed_notifications)(share_prefs_t *pref);
        /* Last battery percentage the LCPU gauge reported. The gauge lives in
           LCPU RAM, which is re-loaded and zeroed on every reset, and it can
           only re-derive SOC from voltage when the cell is at rest — so a
           reset while on the charger used to lose the value entirely. We hand
           this back down at boot; see watch_battery_soc_get/set. */
        void (*read_battery_soc)(share_prefs_t *pref);
        void (*write_battery_soc)(share_prefs_t *pref);
    } WatchPrefs_t;

    /* Last battery percentage restored from / staged for flash. 0 means
       "nothing stored", which the gauge treats as no seed at all. */
    extern uint8_t watch_battery_soc_get(void);
    extern void watch_battery_soc_set(uint8_t percent);

    /* 手機 app 綁定的訂閱制 AI 平台(SKAI_LINK KEY_AI_PROVIDERS 0x31)。bit 順序 = 手錶
       app 清單上的畫圖順序。set 只在值改變時才排一次非同步存檔,可從 BLE parse thread 呼叫。 */
#define WATCH_AI_PROVIDER_CHATGPT (1u << 0)
#define WATCH_AI_PROVIDER_CLAUDE  (1u << 1)
#define WATCH_AI_PROVIDER_GEMINI  (1u << 2)
#define WATCH_AI_PROVIDER_ALL     (WATCH_AI_PROVIDER_CHATGPT | WATCH_AI_PROVIDER_CLAUDE | WATCH_AI_PROVIDER_GEMINI)
    extern uint8_t watch_ai_providers_get(void);
    extern void watch_ai_providers_set(uint8_t mask);

    /* 觸控板/飛鼠/滾輪手感(SKAI_LINK KEY_INPUT_PREFS 0x35,手機 slider)。百分比 100 = 原本
       寫死的手感;idle_s = 觸控板閒置幾秒回錶盤(lite OS)。set 會 clamp、只在值改變時排一次
       非同步存檔,可從 BLE parse thread 呼叫;get 讀 byte 欄位,任何 thread 都可讀。 */
#define WATCH_INPUT_PCT_MIN        20
#define WATCH_INPUT_PCT_MAX        250
#define WATCH_INPUT_PCT_DEFAULT    100
#define WATCH_INPUT_IDLE_S_MIN     1
#define WATCH_INPUT_IDLE_S_MAX     30
#define WATCH_INPUT_IDLE_S_DEFAULT 2
    typedef struct
    {
        uint8_t air_pct;    /* 飛鼠游標 */
        uint8_t pad_pct;    /* 觸控板游標(含拖曳) */
        uint8_t scroll_pct; /* 滾輪環 */
        uint8_t idle_s;     /* 觸控板閒置回錶盤秒數 */
    } watch_input_prefs_t;
    extern const watch_input_prefs_t *watch_input_prefs_get(void);
    extern void watch_input_prefs_set(const watch_input_prefs_t *p);
    /* v * pct / 100,捨去的小數存在 *rem 帶到下一次 —— 低靈敏度慢慢滑也不會被截成 0。
       每個輸出來源(每軸)各自一個 rem。 */
    extern int watch_input_scale(int v, int pct, int *rem);

    extern SkaiWatchSysType_t SkaiWatchSys;
    extern WatchPrefs_t WatchPrefs;
    extern void watch_config_struct_flash_read(void);

    /* Persist SkaiWatchSys.alarms[] + alarm_num to share_prefs immediately.
       Caller-friendly wrapper around open_watch_prefs / write_alarms / close. */
    extern void watch_prefs_save_alarms(void);

    /* Async twin of watch_prefs_save_alarms above — posts to the storage worker
       thread and returns immediately. Use from the BLE event thread (KE_EVT2)
       or any small-stack / latency-sensitive context: share_prefs is opened
       only on the worker's generous stack (fixes the KE_EVT2 STKOF). */
    extern void watch_prefs_save_alarms_async(void);
    /* Off-thread twin of store_watch_prefs(key) — same worker, keyed save. */
    extern void store_watch_prefs_async(watch_prefs_key key);

    typedef enum
    {
        Notify_calendar,
        Notify_facebook,
        Notify_facetime,
        Notify_instagram,
        Notify_kakaotalk,
        Notify_line,
        Notify_linkedin,
        Notify_mail,
        Notify_messenger,
        Notify_others,
        Notify_QQ,
        Notify_skype,
        Notify_SMS,
        Notify_snap,
        Notify_twitter,
        Notify_wechat,
        Notify_whatsapp,
        Notify_gmail,
        Notify_dingtalk,
        Notify_googlechat,
        Notify_discord,
        Notify_youtube,
        Notify_tiktok,
        Notify_telegram,
        Notify_twitch,
        Notify_slack,
        Notify_lark,
        Notify_reddit,
        Notify_Skaiwalk,
        NOTIFICATION_APP_QUANTITY,
    } Notifications_Type; // NOTIFICATIONS_TYPE;

    /******************************************************************************
     *                              BT status parameters
     ******************************************************************************/
#define MSG_DATA_PACKAGE_LEN 64

    extern void watch_storage_api_lock(void);
    extern void watch_storage_api_unlock(void);

    extern void reset_watch_config(void);
    extern void watch_config_struct_flash_write(void);
    extern void watch_config_data_init(void);
    extern bool imu_raw_data_collection;
    extern bool imu_mouse_data_collection;
#ifdef __cplusplus
}
#endif

#endif //__watch_GLOBAL_DATA_H__
