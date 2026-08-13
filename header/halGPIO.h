/*******************************************
Final Lab
Submitted by: Matty Rotman and Hagai Josef

*******************************************/
#ifndef _halGPIO_H_
#define _halGPIO_H_

#include  "..\header\bsp_msp430x2xx.h"
 
#include  "..\header\app.h"       	// private library - APP layer

// ------------------------- File System definitions -------------------------

#define FS_MAX_FILES                 10
#define FS_FILE_NAME_MAX_LEN         12
#define FS_STORAGE_SEGMENT_COUNT     4
#define FS_STORAGE_SEGMENT_SIZE      0x0200
#define FS_STORAGE_SIZE              (FS_STORAGE_SEGMENT_COUNT * FS_STORAGE_SEGMENT_SIZE)
#define FS_STORAGE_BASE              0xF000
#define FS_STORAGE_LIMIT             (FS_STORAGE_BASE + FS_STORAGE_SIZE)
#define FS_DIRECTORY_SEGMENT_COUNT   3
#define FS_INFO_SEGMENT_SIZE         0x0040
#define FS_INFO_SEGMENT_BASE         0x1080
#define FS_INFO_ACTIVE_SEG_ADDR      0x10C0
#define FS_DIRECTORY_MAGIC           0x3A

typedef enum {
    FILE_TYPE_NONE  = 0,
    FILE_TYPE_SCRIPT = 1,
    FILE_TYPE_TEXT   = 2
} FileType;

typedef struct {
    FileType type;
    unsigned int start_offset;   /* Offset from FS_STORAGE_BASE */
    unsigned int stored_length;  /* Header + payload length */
    unsigned int data_length;    /* Only payload length */
    unsigned int header_size;    /* Bytes before payload */
    char name[FS_FILE_NAME_MAX_LEN];
} FileDescriptor;

#pragma pack(push, 1)
typedef struct {
    unsigned int start_offset;
    unsigned int stored_length;
    unsigned char type;
    unsigned char header_size; /* bytes between start_offset and payload start */
} PackedFileEntry;
#pragma pack(pop)

#if !defined(__STDC_VERSION__) || (__STDC_VERSION__ < 201112L)
typedef char PackedFileEntry_must_be_6_bytes[(sizeof(PackedFileEntry) == 6) ? 1 : -1];
#endif

void fs_init(void);
void fs_format(void);
const PackedFileEntry *fs_get_directory(void);
int  fs_read_file_descriptor(unsigned char index, FileDescriptor *out_desc);
int  fs_read_file_payload(unsigned char index, unsigned char *buffer, unsigned int buffer_size, unsigned int *out_length);
int  fs_delete_file(unsigned char index);
void fs_set_directory_dirty(void);
unsigned int fs_get_next_free_offset(void);
void fs_set_next_free_offset(unsigned int offset);
int  fs_allocate_region(FileType type, unsigned char name_len, unsigned int payload_length,
                        unsigned int *out_start_offset, unsigned int *out_header_size, unsigned char *out_entry_index);
int  fs_finalize_region(unsigned char entry_index, FileType type, unsigned int start_offset,
                        unsigned int header_size, unsigned int payload_length);
void fs_write_file_header(unsigned int start_address, FileType type, const char *name,
                          unsigned char name_len, unsigned int payload_length);
//------Exporting configuration functions and variables to higher hierarchies-----------


// General variables
extern enum FSMstate state;        
extern enum SYSmode lpm_mode;
extern char calibration_buffer[11];


// Variables used for Object detector function
extern enum FSM_object_detector object_detector_state;

// Variables used for Telemeter function
extern enum FSM_telemeter telemeter_state;
extern char telemeter_angle_str[4];
extern int telemeter_angle_value;
extern int telemeter_distance_str[4];

// Variables used for Light Detector function
extern enum FSM_light_detector light_detector_state;
extern char ldr_value_str[5];
extern int calibration_slot_index;
extern int ldr_average_sample;
extern int ldr_sample_left;
extern int ldr_sample_right;
extern void write_with_addr_flash_char(char, int);



// Variables used for Light & Object Detector function
extern enum FSM_light_object_detector state_light_object_detector;

// Variables used for script menu
extern enum FSM_script state_script;
extern char opcode [3];
extern char   arg1 [3];
extern char   arg2 [3];
extern int  opcode_int;
extern int    arg1_int;
extern int    arg2_int;

extern int diff;

typedef enum {
    file_list_action_none = 0,
    file_list_action_next,
    file_list_action_select
} FileListAction;

typedef enum {
    file_view_action_none = 0,
    file_view_action_scroll,
    file_view_action_exit
} FileViewAction;

extern unsigned char file_list_active;
extern unsigned char file_view_active;
extern FileListAction file_list_action;
extern FileViewAction file_view_action;

typedef enum {
    file_rx_idle = 0,
    file_rx_wait_type,
    file_rx_wait_name_len,
    file_rx_receive_name,
    file_rx_wait_len_low,
    file_rx_wait_len_high,
    file_rx_allocate_region,
    file_rx_receive_payload
} FileRxState;

extern FileRxState file_rx_state;
extern FileType file_rx_target_type;
extern unsigned char file_rx_name_length;
extern char file_rx_name[FS_FILE_NAME_MAX_LEN];
extern unsigned int file_rx_expected_length;
extern unsigned int file_rx_received;
extern unsigned int file_rx_payload_address;
extern unsigned char file_rx_entry_index;
extern unsigned int file_rx_header_size;
extern unsigned char file_rx_complete;
extern unsigned char file_rx_error;
extern unsigned int file_rx_start_offset;
extern unsigned int file_rx_write_address;
extern unsigned char file_rx_chunk_count;
extern unsigned char file_execute_dir_index;
extern unsigned char file_execute_pending;
extern unsigned char file_directory_request;


// Functions
extern __interrupt void PBs_handler(void);
extern __interrupt void Timer_1_ISR(void);
extern __interrupt void Timer_2_ISR(void);
extern __interrupt void adc_inter(void);

extern void enable_timerA0(void);
extern void enable_timerA1(void);
extern void reset_timerA0(void);
extern void reset_timerA1(void);
extern void disable_timerA0(void);
extern void disable_timerA1(void);
extern void timer_delay_ticks(unsigned int ticks);
extern void enable_ADC(void);
extern void disable_ADC(void);
extern void ADCconfigLDR1();
extern void ADCconfigLDR2();

extern unsigned int sample_ADC();
extern void uart_send_distance_reading();
extern void uart_send_angle_reading();
extern void send_opcode();
extern void send_char(char);
extern void send_char_blocking(char);
extern void uart_send_ldr_reading();
extern void send_calib();
extern void flash_erase_segment(unsigned int addr);
extern void flash_write_bytes(unsigned int addr, const char *data, unsigned int length);
extern void flash_write_word(unsigned int addr, unsigned int value);
extern unsigned int flash_read_word(unsigned int addr);

extern void sysConfig(void);
extern void commConfig(void);
extern void servo_apply_pulse_width(int);
extern void pwmOutTrigConfig();

extern void disable_flash_write();

extern void delay(unsigned int);
extern void enterLPM(unsigned char);

extern void enable_interrupts();
extern void disable_interrupts();

extern void lcd_cmd(unsigned char);
extern void lcd_data(unsigned char);
extern void lcd_init();
extern void lcd_strobe();
extern void lcd_cursor2();
extern void lcd_cursorLeft();
extern void lcd_puts(const char *);

extern void DelayMs(unsigned int);
extern void DelayUs(unsigned int);

#endif



