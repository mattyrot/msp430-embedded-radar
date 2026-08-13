/*******************************************
Final Lab
Submitted by: Matty Rotman and Hagai Josef

*******************************************/
#include  "..\header\api.h"     		// private library - API layer
//#include  "..\header\app.h"           // private library - APP layer
#include  "..\header\halGPIO.h"
#include "stdio.h"
#include "string.h"
#include <stdlib.h>

#ifndef SEG_BASE
#define SEG_BASE(addr) ((addr) & (~(FLASH_SEG_SIZE - 1)))
#endif

#define FS_HEADER_MAGIC 0xA5
#define FS_DIRECTORY_VERSION 0x01

typedef struct __attribute__((packed)) {
    unsigned char magic;
    unsigned char type;
    unsigned char name_len;
    unsigned char reserved;
    unsigned int payload_length;
} FileHeader;

typedef char FileHeader_must_be_6_bytes[(sizeof(FileHeader) == 6) ? 1 : -1];

static PackedFileEntry g_directory[FS_MAX_FILES];
static unsigned int g_next_free_offset = 0;
static unsigned char g_active_directory_segment = 0;
static unsigned char g_directory_dirty = 0;

static unsigned int fs_directory_address(void);
static void fs_load_directory(void);
static void fs_commit_directory(void);
static void fs_unpack_entry(unsigned char index, const PackedFileEntry *entry);
static void fs_zero_entry(unsigned char index);
static void fs_sanitize_directory(void);
static int fs_find_free_entry(void);
static int fs_store_file(FileType type, const char *name, const unsigned char *data, unsigned int length);
static unsigned int fs_calc_header_size(unsigned char name_len);
static unsigned char fs_validate_name(const char *name, unsigned char *out_len);
static void fs_internal_write_header(unsigned int start_address, FileType type, const char *name, unsigned char name_len, unsigned int payload_length);
static int fs_copy_payload(unsigned int start_address, const unsigned char *data, unsigned int length);
static unsigned int fs_align_offset(unsigned int offset);

void fs_init(void){
    unsigned char stored_segment = *((const unsigned char *)FS_INFO_ACTIVE_SEG_ADDR);
    if (stored_segment >= FS_DIRECTORY_SEGMENT_COUNT){
        stored_segment = 0;
        flash_erase_segment(FS_INFO_ACTIVE_SEG_ADDR);
        flash_write_bytes(FS_INFO_ACTIVE_SEG_ADDR, (const char *)&stored_segment, 1);
    }
    g_active_directory_segment = stored_segment;
    fs_load_directory();
}

static int fs_store_file(FileType type, const char *name, const unsigned char *data, unsigned int length){
    unsigned char name_len;
    unsigned int header_size;
    unsigned int stored_length;
    unsigned int aligned_offset;
    unsigned int new_next_offset;
    int entry_index;
    unsigned int start_offset;
    unsigned int start_address;

    if (type == FILE_TYPE_NONE || name == NULL || data == NULL || length == 0){
        return -1;
    }

    if (!fs_validate_name(name, &name_len)){
        return -2;
    }

    header_size = fs_calc_header_size(name_len);
    stored_length = header_size + length;
    if (stored_length > FS_STORAGE_SIZE){
        return -3;
    }

    aligned_offset = fs_align_offset(g_next_free_offset);
    new_next_offset = aligned_offset + stored_length;
    if (new_next_offset > FS_STORAGE_SIZE){
        fs_format();
        aligned_offset = fs_align_offset(g_next_free_offset);
        new_next_offset = aligned_offset + stored_length;
        if (new_next_offset > FS_STORAGE_SIZE){
            return -4;
        }
    }

    entry_index = fs_find_free_entry();
    if (entry_index < 0){
        fs_format();
        entry_index = fs_find_free_entry();
        aligned_offset = fs_align_offset(g_next_free_offset);
        new_next_offset = aligned_offset + stored_length;
        if (entry_index < 0 || new_next_offset > FS_STORAGE_SIZE){
            return -5;
        }
    }

    start_offset = aligned_offset;
    start_address = FS_STORAGE_BASE + start_offset;

    fs_internal_write_header(start_address, type, name, name_len, length);
    if (!fs_copy_payload(start_address + header_size, data, length)){
        return -6;
    }

    g_directory[entry_index].start_offset = start_offset;
    g_directory[entry_index].stored_length = stored_length;
    g_directory[entry_index].type = (unsigned char)type;
    g_directory[entry_index].header_size = (unsigned char)header_size;

    g_next_free_offset = new_next_offset;
    g_directory_dirty = 1;
    fs_commit_directory();
    return entry_index;
}

int fs_read_file_descriptor(unsigned char index, FileDescriptor *out_desc){
    if (index >= FS_MAX_FILES || out_desc == NULL){
        return 0;
    }
    if (g_directory[index].type == FILE_TYPE_NONE){
        return 0;
    }

    fs_unpack_entry(index, &g_directory[index]);
    if (g_directory[index].type == FILE_TYPE_NONE){
        return 0;
    }

    out_desc->type = (FileType)g_directory[index].type;
    out_desc->start_offset = g_directory[index].start_offset;
    out_desc->stored_length = g_directory[index].stored_length;
    out_desc->header_size = g_directory[index].header_size;

    {
        unsigned int header_address = FS_STORAGE_BASE + g_directory[index].start_offset;
        const FileHeader *header = (const FileHeader *)header_address;
        unsigned char name_len = header->name_len;
        unsigned int payload_length = header->payload_length;
        unsigned int header_size = g_directory[index].header_size;
        const char *name_ptr = (const char *)(header_address + sizeof(FileHeader));
        memset(out_desc->name, 0, sizeof(out_desc->name));
        if (name_len >= FS_FILE_NAME_MAX_LEN){
            name_len = FS_FILE_NAME_MAX_LEN - 1;
        }
        memcpy(out_desc->name, name_ptr, name_len);
        out_desc->data_length = payload_length;
        if (header_size == 0){
            out_desc->header_size = fs_calc_header_size(name_len);
        }
    }
    return 1;
}

int fs_read_file_payload(unsigned char index, unsigned char *buffer, unsigned int buffer_size, unsigned int *out_length){
    if (index >= FS_MAX_FILES || buffer == NULL){
        return 0;
    }
    if (g_directory[index].type == FILE_TYPE_NONE){
        return 0;
    }

    {
        unsigned int header_address = FS_STORAGE_BASE + g_directory[index].start_offset;
        const FileHeader *header = (const FileHeader *)header_address;
        unsigned int payload_length = header->payload_length;
        unsigned char name_len = header->name_len;
        unsigned int header_size = g_directory[index].header_size;
        const unsigned char *payload_ptr;
        if (header_size == 0){
            header_size = fs_calc_header_size(name_len);
        }
        payload_ptr = (const unsigned char *)(header_address + header_size);
        if (buffer_size < payload_length){
            return 0;
        }
        memcpy(buffer, payload_ptr, payload_length);
        if (out_length != NULL){
            *out_length = payload_length;
        }
    }
    return 1;
}

int fs_delete_file(unsigned char index){
    if (index >= FS_MAX_FILES){
        return 0;
    }
    if (g_directory[index].type == FILE_TYPE_NONE){
        return 1;
    }

    fs_zero_entry(index);
    g_directory_dirty = 1;
    fs_commit_directory();
    return 1;
}

void fs_set_directory_dirty(void){
    g_directory_dirty = 1;
}

const PackedFileEntry *fs_get_directory(void){
    return g_directory;
}

unsigned int fs_get_next_free_offset(void){
    return g_next_free_offset;
}

void fs_set_next_free_offset(unsigned int offset){
    g_next_free_offset = fs_align_offset(offset);
    g_directory_dirty = 1;
}

int fs_allocate_region(FileType type, unsigned char name_len, unsigned int payload_length,
                       unsigned int *out_start_offset, unsigned int *out_header_size, unsigned char *out_entry_index){
    unsigned int header_size;
    unsigned int stored_length;
    unsigned int aligned_offset;
    unsigned int new_next_offset;
    int entry_index;

    if (type == FILE_TYPE_NONE || payload_length == 0 || name_len == 0 ||
        name_len >= FS_FILE_NAME_MAX_LEN || out_start_offset == NULL ||
        out_header_size == NULL || out_entry_index == NULL){
        return -1;
    }

    header_size = fs_calc_header_size(name_len);
    stored_length = header_size + payload_length;
    if (stored_length > FS_STORAGE_SIZE){
        return -2;
    }

    aligned_offset = fs_align_offset(g_next_free_offset);
    new_next_offset = aligned_offset + stored_length;
    if (new_next_offset > FS_STORAGE_SIZE){
        fs_format();
        aligned_offset = fs_align_offset(g_next_free_offset);
        new_next_offset = aligned_offset + stored_length;
        if (new_next_offset > FS_STORAGE_SIZE){
            return -3;
        }
    }

    entry_index = fs_find_free_entry();
    if (entry_index < 0){
        fs_format();
        entry_index = fs_find_free_entry();
        aligned_offset = fs_align_offset(g_next_free_offset);
        new_next_offset = aligned_offset + stored_length;
        if (entry_index < 0 || new_next_offset > FS_STORAGE_SIZE){
            return -4;
        }
    }

    *out_start_offset = aligned_offset;
    *out_header_size = header_size;
    *out_entry_index = (unsigned char)entry_index;
    g_next_free_offset = new_next_offset;
    g_directory_dirty = 1;
    return 0;
}

int fs_finalize_region(unsigned char entry_index, FileType type, unsigned int start_offset,
                       unsigned int header_size, unsigned int payload_length){
    unsigned int stored_length;
    if (entry_index >= FS_MAX_FILES || type == FILE_TYPE_NONE){
        return 0;
    }

    stored_length = header_size + payload_length;
    if ((start_offset + stored_length) > FS_STORAGE_SIZE){
        return 0;
    }

    g_directory[entry_index].start_offset = start_offset;
    g_directory[entry_index].stored_length = stored_length;
    g_directory[entry_index].header_size = (unsigned char)header_size;
    g_directory[entry_index].type = (unsigned char)type;
    g_directory_dirty = 1;
    fs_commit_directory();
    return 1;
}

void fs_write_file_header(unsigned int start_address, FileType type, const char *name,
                          unsigned char name_len, unsigned int payload_length){
    fs_internal_write_header(start_address, type, name, name_len, payload_length);
}

static unsigned int fs_directory_address(void){
    return FS_INFO_SEGMENT_BASE + ((unsigned int)g_active_directory_segment * FS_INFO_SEGMENT_SIZE);
}

static void fs_load_directory(void){
    unsigned int dir_addr = fs_directory_address();
    const unsigned char *raw = (const unsigned char *)dir_addr;
    unsigned char i;

    if (raw[0] != FS_DIRECTORY_MAGIC || raw[1] != FS_DIRECTORY_VERSION){
        fs_format();
        return;
    }

    g_next_free_offset = (unsigned int)raw[2] | ((unsigned int)raw[3] << 8);
    for (i = 0; i < FS_MAX_FILES; ++i){
        const PackedFileEntry *entry = (const PackedFileEntry *)(raw + 4 + (i * sizeof(PackedFileEntry)));
        g_directory[i] = *entry;
        fs_unpack_entry(i, entry);
    }
    fs_sanitize_directory();
    g_directory_dirty = 0;
}

static void fs_commit_directory(void){
    unsigned int dir_addr = fs_directory_address();
    unsigned char buffer[FS_INFO_SEGMENT_SIZE];
    unsigned char i;

    if (!g_directory_dirty){
        return;
    }

    memset(buffer, 0xFF, sizeof(buffer));
    buffer[0] = FS_DIRECTORY_MAGIC;
    buffer[1] = FS_DIRECTORY_VERSION;
    buffer[2] = (unsigned char)(g_next_free_offset & 0xFF);
    buffer[3] = (unsigned char)((g_next_free_offset >> 8) & 0xFF);

    for (i = 0; i < FS_MAX_FILES; ++i){
        memcpy(buffer + 4 + (i * sizeof(PackedFileEntry)), &g_directory[i], sizeof(PackedFileEntry));
    }

    flash_erase_segment(dir_addr);
    flash_write_bytes(dir_addr, (const char *)buffer, sizeof(buffer));
    g_directory_dirty = 0;
}

static void fs_unpack_entry(unsigned char index, const PackedFileEntry *entry){
    unsigned int start_offset = entry->start_offset;
    unsigned int stored_length = entry->stored_length;
    unsigned int header_address;
    const FileHeader *header;
    unsigned int header_size;

    if (entry->type == FILE_TYPE_NONE){
        fs_zero_entry(index);
        return;
    }

    if ((start_offset + stored_length) > FS_STORAGE_SIZE){
        fs_zero_entry(index);
        return;
    }

    header_address = FS_STORAGE_BASE + start_offset;
    header = (const FileHeader *)header_address;
    if (header->magic != FS_HEADER_MAGIC){
        fs_zero_entry(index);
        return;
    }

    header_size = fs_calc_header_size(header->name_len);
    if (header_size != entry->header_size){
        fs_zero_entry(index);
        return;
    }

    if ((header_size + header->payload_length) != stored_length){
        fs_zero_entry(index);
        return;
    }
}

static void fs_zero_entry(unsigned char index){
    g_directory[index].start_offset = 0;
    g_directory[index].stored_length = 0;
    g_directory[index].type = FILE_TYPE_NONE;
    g_directory[index].header_size = 0;
}

static int fs_find_free_entry(void){
    unsigned char i;

    for (i = 0; i < FS_MAX_FILES; ++i){
        if (g_directory[i].type == FILE_TYPE_NONE){
            return i;
        }
    }

    return -1;
}

static void fs_sanitize_directory(void){
    unsigned char i;
    unsigned int max_end = 0;

    for (i = 0; i < FS_MAX_FILES; ++i){
        if (g_directory[i].type != FILE_TYPE_NONE){
            unsigned int end = g_directory[i].start_offset + g_directory[i].stored_length;
            if (end > max_end){
                max_end = end;
            }
        }
    }
    if (max_end > FS_STORAGE_SIZE){
        max_end = FS_STORAGE_SIZE;
    }
    g_next_free_offset = fs_align_offset(max_end);
}

void fs_format(void){
    unsigned char entry;
    unsigned char segment;

    for (entry = 0; entry < FS_MAX_FILES; ++entry){
        fs_zero_entry(entry);
    }

    g_next_free_offset = 0;
    g_directory_dirty = 1;

    for (segment = 0; segment < FS_STORAGE_SEGMENT_COUNT; ++segment){
        unsigned int segment_address = FS_STORAGE_BASE + ((unsigned int)segment * FS_STORAGE_SEGMENT_SIZE);
        flash_erase_segment(segment_address);
    }

    fs_commit_directory();
}

static unsigned int fs_calc_header_size(unsigned char name_len){
    return (unsigned int)(sizeof(FileHeader) + name_len);
}

static unsigned char fs_validate_name(const char *name, unsigned char *out_len){
    unsigned char len;
    if (name == NULL){
        return 0;
    }

    for (len = 0; len < (FS_FILE_NAME_MAX_LEN - 1); ++len){
        if (name[len] == '\0'){
            break;
        }
    }
    if (len == 0){
        return 0;
    }
    if (out_len != NULL){
        *out_len = len;
    }
    return 1;
}

static void fs_internal_write_header(unsigned int start_address, FileType type, const char *name, unsigned char name_len, unsigned int payload_length){
    FileHeader header;
    header.magic = FS_HEADER_MAGIC;
    header.type = (unsigned char)type;
    header.name_len = name_len;
    header.reserved = 0;
    header.payload_length = payload_length;
    flash_write_bytes(start_address, (const char *)&header, sizeof(header));
    flash_write_bytes(start_address + sizeof(header), name, name_len);
}

static int fs_copy_payload(unsigned int start_address, const unsigned char *data, unsigned int length){
    flash_write_bytes(start_address, (const char *)data, length);
    return 1;
}

static unsigned int fs_align_offset(unsigned int offset){
    return (offset + 1) & ~1;
}

#define FILE_LINE_CHARS        16
#define FILE_PAGE_CHARS        (FILE_LINE_CHARS * 2)
#define FILE_PAGE_BYTES_TEXT   FILE_PAGE_CHARS
#define FILE_PAGE_BYTES_SCRIPT (FILE_PAGE_CHARS / 2)

typedef struct {
    unsigned char dir_index;
} FileMenuEntry;

static FileMenuEntry file_menu_entries[FS_MAX_FILES];
static unsigned char file_menu_count = 0;
static unsigned char file_menu_cursor = 0;
static unsigned char file_view_dir_index = 0xFF;
static unsigned int file_view_start_offset = 0;
static unsigned int file_view_header_size = 0;
static unsigned int file_view_data_length = 0;
static unsigned int file_view_offset = 0;
static unsigned char file_view_hex_mode = 0;

static const char HEX_DIGITS[] = "0123456789ABCDEF";

static unsigned char file_mode_active = 0;

static void file_mode_format_size_field(char *out, unsigned int size){
    unsigned char idx;
    unsigned int value = size;

    if (value > 9999){
        value = 9999;
    }

    for (idx = 0; idx < 4; ++idx){
        out[idx] = ' ';
    }

    idx = 4;
    do {
        unsigned int digit = value % 10;
        out[--idx] = (char)('0' + digit);
        value /= 10;
    } while (value > 0 && idx > 0);
}

static void file_mode_refresh_entries(void);
static void file_mode_display_entry(void);
static void file_mode_display_empty(void);
static void file_mode_prepare_view(FileMenuEntry *entry);
static void file_mode_render_page(void);
static void file_mode_scroll_page(void);
static void file_mode_close_view(void);
static void lcd_print_line16(const char *text);
static int  file_mode_allocate_region(void);
static void file_mode_reset_reception(void);
static void file_mode_receive_file(void);
static void file_mode_execute_request(void);
static void file_mode_send_directory(void);
static void script_send_keepalive(void);

static void lcd_print_line16(const char *text){
    char buffer[FILE_LINE_CHARS + 1];
    unsigned char i = 0;

    if (text != NULL){
        while (i < FILE_LINE_CHARS && text[i] != '\0'){
            buffer[i] = text[i];
            ++i;
        }
    }

    while (i < FILE_LINE_CHARS){
        buffer[i++] = ' ';
    }

    buffer[FILE_LINE_CHARS] = '\0';
    lcd_puts(buffer);
}

static void file_mode_refresh_entries(void){
    const PackedFileEntry *directory = fs_get_directory();
    unsigned char i;

    file_menu_count = 0;
    for (i = 0; i < FS_MAX_FILES; ++i){
        if (directory[i].type == FILE_TYPE_NONE){
            continue;
        }

        FileDescriptor descriptor;
        if (fs_read_file_descriptor(i, &descriptor)){
            FileMenuEntry *entry = &file_menu_entries[file_menu_count];
            entry->dir_index = i;
            ++file_menu_count;
            if (file_menu_count >= FS_MAX_FILES){
                break;
            }
        }
    }

    if (file_menu_cursor >= file_menu_count){
        file_menu_cursor = 0;
    }
}

static void file_mode_display_empty(void){
    lcd_clear();
    lcd_print_line16("No Files Available");
    lcd_cursor2();
    lcd_print_line16("PB1 Exit");
}

static void file_mode_display_entry(void){
    char second_line[FILE_LINE_CHARS + 1];
    FileMenuEntry *entry;
    FileDescriptor descriptor;

    if (file_menu_count == 0){
        file_mode_display_empty();
        return;
    }

    entry = &file_menu_entries[file_menu_cursor];
    if (!fs_read_file_descriptor(entry->dir_index, &descriptor)){
        lcd_clear();
        lcd_print_line16("File Unavailable");
        lcd_cursor2();
        lcd_print_line16("PB1 Exit");
        return;
    }

    lcd_clear();
    lcd_print_line16(descriptor.name);

    memset(second_line, ' ', FILE_LINE_CHARS);
    second_line[FILE_LINE_CHARS] = '\0';

    {
        unsigned int size = descriptor.data_length;
        char type_char = (descriptor.type == FILE_TYPE_TEXT) ? 'T' : 'S';
        char size_field[4];
        const char *suffix = "B PB0> PB1";
        unsigned char i;
        unsigned char offset = 0;

        second_line[offset++] = type_char;
        file_mode_format_size_field(size_field, size);
        for (i = 0; i < 4 && offset < FILE_LINE_CHARS; ++i){
            second_line[offset++] = size_field[i];
        }
        if (offset < FILE_LINE_CHARS){
            second_line[offset++] = 'B';
        }
        for (i = 0; suffix[i] != '\0' && offset < FILE_LINE_CHARS; ++i){
            second_line[offset++] = suffix[i];
        }
    }

    lcd_cursor2();
    lcd_puts(second_line);
}

static void file_mode_prepare_view(FileMenuEntry *entry){
    FileDescriptor descriptor;

    if (entry == NULL){
        return;
    }

    if (!fs_read_file_descriptor(entry->dir_index, &descriptor)){
        file_view_dir_index = 0xFF;
        return;
    }

    file_view_dir_index = entry->dir_index;
    file_view_start_offset = descriptor.start_offset;
    file_view_header_size = descriptor.header_size;
    file_view_data_length = descriptor.data_length;
    file_view_offset = 0;
    file_view_hex_mode = (descriptor.type == FILE_TYPE_SCRIPT) ? 1 : 0;
}

static void file_mode_render_page(void){
    char page_buffer[FILE_PAGE_CHARS];
    char line1[FILE_LINE_CHARS + 1];
    char line2[FILE_LINE_CHARS + 1];
    unsigned int bytes_per_page;
    unsigned int bytes_available;
    unsigned int i;
    const unsigned char *payload;

    if (file_view_dir_index == 0xFF){
        return;
    }

    if (file_view_data_length == 0){
        lcd_clear();
        lcd_print_line16("Empty File");
        lcd_cursor2();
        lcd_print_line16("PB1 Exit");
        return;
    }

    if (file_view_offset >= file_view_data_length){
        file_view_offset = 0;
    }

    payload = (const unsigned char *)(FS_STORAGE_BASE + file_view_start_offset + file_view_header_size);
    memset(page_buffer, ' ', sizeof(page_buffer));

    if (file_view_hex_mode){
        bytes_per_page = FILE_PAGE_BYTES_SCRIPT;
        bytes_available = file_view_data_length - file_view_offset;
        if (bytes_available > bytes_per_page){
            bytes_available = bytes_per_page;
        }
        for (i = 0; i < bytes_available; ++i){
            unsigned char value = payload[file_view_offset + i];
            page_buffer[i * 2] = HEX_DIGITS[(value >> 4) & 0x0F];
            page_buffer[(i * 2) + 1] = HEX_DIGITS[value & 0x0F];
        }
    } else {
        bytes_per_page = FILE_PAGE_BYTES_TEXT;
        bytes_available = file_view_data_length - file_view_offset;
        if (bytes_available > bytes_per_page){
            bytes_available = bytes_per_page;
        }
        for (i = 0; i < bytes_available; ++i){
            char c = (char)payload[file_view_offset + i];
            if (c == '\r' || c == '\n'){
                c = ' ';
            } else if ((unsigned char)c < 0x20 || (unsigned char)c > 0x7E){
                c = ' ';
            }
            page_buffer[i] = c;
        }
    }

    memcpy(line1, page_buffer, FILE_LINE_CHARS);
    memcpy(line2, page_buffer + FILE_LINE_CHARS, FILE_LINE_CHARS);
    line1[FILE_LINE_CHARS] = '\0';
    line2[FILE_LINE_CHARS] = '\0';

    lcd_clear();
    lcd_puts(line1);
    lcd_cursor2();
    lcd_puts(line2);
}

static void file_mode_scroll_page(void){
    unsigned int step = file_view_hex_mode ? FILE_PAGE_BYTES_SCRIPT : FILE_PAGE_BYTES_TEXT;

    if (file_view_dir_index == 0xFF || step == 0){
        return;
    }

    if (file_view_data_length <= step){
        file_view_offset = 0;
    } else {
        file_view_offset += step;
        if (file_view_offset >= file_view_data_length){
            file_view_offset = 0;
        }
    }
}

static void file_mode_close_view(void){
    file_view_dir_index = 0xFF;
    file_view_start_offset = 0;
    file_view_header_size = 0;
    file_view_data_length = 0;
    file_view_offset = 0;
    file_view_hex_mode = 0;
}

static int file_mode_allocate_region(void){
    unsigned int start_offset;
    unsigned int header_size;
    unsigned char entry_index;
    int status;

    status = fs_allocate_region(file_rx_target_type,
                                file_rx_name_length,
                                file_rx_expected_length,
                                &start_offset,
                                &header_size,
                                &entry_index);
    if (status != 0){
        return status;
    }

    file_rx_start_offset = start_offset;
    file_rx_header_size = header_size;
    file_rx_entry_index = entry_index;
    file_rx_payload_address = FS_STORAGE_BASE + start_offset + header_size;
    file_rx_write_address = file_rx_payload_address;

    fs_write_file_header(FS_STORAGE_BASE + start_offset,
                         file_rx_target_type,
                         file_rx_name,
                         file_rx_name_length,
                         file_rx_expected_length);

    file_rx_state = file_rx_receive_payload;
    send_char('r');
    return 0;
}

static void file_mode_reset_reception(void){
    file_rx_state = file_rx_idle;
    file_rx_target_type = FILE_TYPE_NONE;
    file_rx_complete = 0;
    file_rx_error = 0;
    file_rx_expected_length = 0;
    file_rx_received = 0;
    file_rx_chunk_count = 0;
}

static void file_mode_receive_file(void){
    unsigned char allocation_done = 0;
    int allocation_status = 0;

    lcd_init();
    lcd_puts((file_rx_target_type == FILE_TYPE_TEXT) ? "Receiving Text" : "Receiving Script");
    lcd_cursor2();
    lcd_print_line16(file_rx_name);

    if (file_rx_expected_length == 0 || file_rx_target_type == FILE_TYPE_NONE){
        send_char('E');
        file_mode_reset_reception();
        state_script = script_idle;
        return;
    }

    while (state == state5){
        if (file_rx_error){
            send_char('E');
            break;
        }

        if (!allocation_done && file_rx_state == file_rx_allocate_region){
            allocation_status = file_mode_allocate_region();
            if (allocation_status != 0){
                file_rx_error = 1;
                send_char('E');
                break;
            }
            allocation_done = 1;
        }

        if (file_rx_complete){
            if (fs_finalize_region(file_rx_entry_index,
                                   file_rx_target_type,
                                   file_rx_start_offset,
                                   file_rx_header_size,
                                   file_rx_expected_length)){
                send_char('K');
                file_mode_refresh_entries();
            } else {
                send_char('E');
            }
            break;
        }

        if (state != state5 || state_script == script_idle){
            break;
        }

        enterLPM(lpm_mode);
    }

    file_mode_reset_reception();
    state_script = script_idle;
}

static void file_mode_execute_request(void){
    FileDescriptor descriptor;

    if (file_execute_dir_index >= FS_MAX_FILES){
        send_char('E');
        file_execute_dir_index = 0xFF;
        return;
    }

    if (!fs_read_file_descriptor(file_execute_dir_index, &descriptor)){
        send_char('E');
        file_execute_dir_index = 0xFF;
        return;
    }

    if (descriptor.type != FILE_TYPE_SCRIPT){
        send_char('e');
        file_execute_dir_index = 0xFF;
        return;
    }

    lcd_init();
    lcd_puts("Playing Script");
    lcd_cursor2();
    lcd_print_line16(descriptor.name);

    play_script_descriptor(&descriptor);
    lcd_clear();
    lcd_puts("Script Done");
    __delay_cycles(400000);
    send_char('K');
    file_execute_dir_index = 0xFF;
}

static void file_mode_send_directory(void){
    unsigned char i;
    unsigned char count = 0;

    file_mode_refresh_entries();
    count = file_menu_count;

    send_char_blocking('L');
    send_char_blocking((char)count);

    for (i = 0; i < file_menu_count; ++i){
        FileMenuEntry *entry = &file_menu_entries[i];
        FileDescriptor descriptor;
    unsigned int length;
    unsigned char name_len = 0;

        if (!fs_read_file_descriptor(entry->dir_index, &descriptor)){
            continue;
        }

        length = descriptor.data_length;
        while (name_len < (FS_FILE_NAME_MAX_LEN - 1) && descriptor.name[name_len] != '\0'){
            ++name_len;
        }

    send_char_blocking((char)entry->dir_index);
    send_char_blocking((descriptor.type == FILE_TYPE_TEXT) ? 'T' : 'S');
    send_char_blocking((char)(length & 0xFF));
    send_char_blocking((char)((length >> 8) & 0xFF));
    send_char_blocking((char)name_len);

        {
            unsigned char n;
            for (n = 0; n < name_len; ++n){
                send_char_blocking(descriptor.name[n]);
            }
        }
    }
}

static void script_send_keepalive(void){
    if (file_mode_active){
        send_char_blocking('W');
    }
}

void script_fsm(void){
    file_mode_active = 1;
    state_script = script_idle;
    while (state == state5){
        switch (state_script){
        case script_idle:
            if (file_directory_request){
                file_directory_request = 0;
                file_mode_send_directory();
            }

            file_mode_refresh_entries();
            file_list_action = file_list_action_none;
            file_list_active = 1;
            file_mode_display_entry();

            while (state == state5 && state_script == script_idle){
                enterLPM(lpm_mode);

                if (file_list_action == file_list_action_next){
                    file_list_action = file_list_action_none;
                    if (file_menu_count > 0){
                        file_menu_cursor = (file_menu_cursor + 1) % file_menu_count;
                        file_mode_display_entry();
                    }
                } else if (file_list_action == file_list_action_select){
                    file_list_action = file_list_action_none;
                    if (file_menu_count == 0){
                        file_mode_display_empty();
                        __delay_cycles(400000);
                    } else {
                        FileMenuEntry *entry = &file_menu_entries[file_menu_cursor];
                        file_list_active = 0;
                        file_mode_prepare_view(entry);
                        state_script = script_view_file;
                    }
                }
            }

            file_list_active = 0;
            break;

        case script_view_file:
            file_view_action = file_view_action_none;
            file_view_active = 1;
            file_mode_render_page();

            while (state == state5 && state_script == script_view_file){
                enterLPM(lpm_mode);

                if (file_view_action == file_view_action_scroll){
                    file_view_action = file_view_action_none;
                    file_mode_scroll_page();
                    file_mode_render_page();
                } else if (file_view_action == file_view_action_exit){
                    file_view_action = file_view_action_none;
                    file_view_active = 0;
                    file_mode_close_view();
                    state_script = script_idle;
                }
            }

            file_view_active = 0;
            break;

        case script_receive_script:
        case script_receive_text:
            file_mode_receive_file();
            break;

        case script_execute:
            file_mode_execute_request();
            state_script = script_idle;
            break;

        case script_sleep:
        default:
            enterLPM(lpm_mode);
            break;
        }
    }

    file_mode_active = 0;
}





//------------------------------------------------------------------------------
// 1. Object Detector function
//------------------------------------------------------------------------------

void object_detector(){

    object_detector_state = detector_sleep;
    while(state == state1){
        // Object Detector FSM

        switch(object_detector_state){
        case detector_sleep:
            lcd_init();
            lcd_puts("Object Detector");
            enterLPM(lpm_mode);
            break;

        case detector_action:
            enable_interrupts();
            lcd_clear();
            lcd_puts("Scanning");
            lcd_cursor2();
            lcd_puts("Environment");
            servo_scan(0, 180, 1);
            object_detector_state = detector_sleep;
            break;
        }
    }
}

//------------------------------------------------------------------------------
// 2. Telemeter function
//------------------------------------------------------------------------------

void telemeter(){

    telemeter_state = tele_sleep;
    while(state == state2){
        // TELEMETER FSM

        switch(telemeter_state){
        case tele_sleep:
            lcd_init();
            lcd_puts("Telemeter");
            enterLPM(lpm_mode);
            break;

        case tele_action:
            enable_interrupts();
            enterLPM(lpm_mode);  // expect to receive angle (array of chars)
            telemeter_angle_value = atoi(telemeter_angle_str);

            move_servo(telemeter_angle_value); // move the servo to deg p

            while(telemeter_state == tele_action){
                servo_deg(telemeter_angle_value); // send measured distance and angle to pc (and LCD)
                __delay_cycles(100000);
            }
            telemeter_state = tele_sleep;
        break;
        }
    }
}


//------------------------------------------------------------------------------
// 3. Light sources detection
//------------------------------------------------------------------------------

void light_detector(){


    light_detector_state = light_sleep;
    while(state == state3){
        // LIGHT DETECTOR FSM

        switch(light_detector_state){
        case light_sleep:
            lcd_init();
            lcd_puts("Light sources");
            enable_interrupts();
            enterLPM(lpm_mode);
            break;

        case light_calibrate:
            lcd_init();
            lcd_puts("Calibrating");
            enable_interrupts();
            enterLPM(lpm_mode);  // expect to PB0 Press
            disable_interrupts();

            LDR(1);             // Sample LDR1 (left), updates the global ldr_value_str buffer
            uart_send_ldr_reading();   // Send value to PC

            __delay_cycles(200000);

            LDR(2);             // Sample LDR2 (right), updates the global ldr_value_str buffer
            uart_send_ldr_reading();   // Send value to PC

            flash_write_calib(ldr_average_sample, 0X10B4 + calibration_slot_index);
            calibration_slot_index++;

            if (calibration_slot_index == 10){
                calibration_slot_index = 0;
                light_detector_state = light_sleep;
                disable_flash_write();
            }
            break;

        case light_scan:
            enable_interrupts();

            servo_scan(0, 180, 2);

            light_detector_state = light_sleep;
            break;
        }
    }
}


//------------------------------------------------------------------------------
// 4. Light sources and Objects detection function (bonus)
//------------------------------------------------------------------------------

void light_object_detector(){
    state_light_object_detector = light_object_sleep;
    while(state == state4){
        // Lights & Object Detector FSM

        switch(state_light_object_detector){
        case light_object_sleep:
            lcd_init();
            lcd_puts("Lights & Object");
            lcd_cursor2();
            lcd_puts("Detector");
            enterLPM(lpm_mode);
            break;

        case light_object_scan:
            enable_interrupts();
            lcd_clear();
            lcd_puts("Scanning");
            lcd_cursor2();
            lcd_puts("Environment");
            servo_scan(0, 180, 3);
            state_light_object_detector = light_object_sleep;
            break;
        }
    }
}



//------------------------------------------------------------------------------
//                                  Servo motor
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------
// Move the servo (straight to the angle)
//------------------------------------------------------------------------------
void move_servo(int angle){
    angle = (angle * 10) + 100;     // angle*(2000-200)/180 + 100

    TIMER1config();

    servo_apply_pulse_width(angle);
    __delay_cycles(500000);

    disable_timerA1();
}

//------------------------------------------------------------------------------
// Move the servo (angle1 to angle2 continuous scan)
//------------------------------------------------------------------------------
void servo_scan(int angle1, int angle2, int dist_or_light_flag){
    int width = 2000;
    int curr_angle = 100;
    int saved_delay = d;
    // d is 50 [10*ms] default
    d = 25;    // Configured to 250 ms (Lower limit is d=5 !)
    TIMER1config();
    TIMER2config();
    curr_angle = (angle1 * 10) + 100;     // angle*(2000-200)/180 + 100   
    width =      (angle2 * 10) + 100;     // angle*(2000-200)/180 + 100    


    calc_and_send_angle(angle1);
    __delay_cycles(50000);
    calc_and_send_angle(angle2);


    servo_apply_pulse_width(curr_angle);
    __delay_cycles(100000);


    while(curr_angle < width){
        script_send_keepalive();
        timer_delay_ticks(16); // wait for configured delay
        curr_angle += 32;
    servo_apply_pulse_width(curr_angle);
        __delay_cycles(50000);
        if (dist_or_light_flag == 1){
            meas_and_send_distance();       // function is changing Timer2 settings!
        }
        else if(dist_or_light_flag == 2){
            meas_and_send_ldr();
            __delay_cycles(100000);

        }
        else if(dist_or_light_flag == 3){
            meas_and_send_distance();       // function is changing Timer2 settings!
            __delay_cycles(100000);
            meas_and_send_ldr();
        }

        TIMER2config();
    }

    __delay_cycles(100000);

    // sending ending signals to PC_side

    if (dist_or_light_flag == 1){
        telemeter_distance_str[0] = '9';
        telemeter_distance_str[1] = '9';
        telemeter_distance_str[2] = '9';
    uart_send_distance_reading();
    }
    else if(dist_or_light_flag == 2 || dist_or_light_flag == 3){
        ldr_value_str[0] = '9';
        ldr_value_str[1] = '9';
        ldr_value_str[2] = '9';
        ldr_value_str[3] = '9';
        uart_send_ldr_reading();
    }

    __delay_cycles(1500000);
    servo_apply_pulse_width(1000); // INIT to 90 deg
    __delay_cycles(1500000);

    disable_timerA1();
    disable_timerA0();
    d = saved_delay;
    TIMER2config();
}

//------------------------------------------------------------------------------
//                    Ultrasonic sensor and LDRs
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------
// Measure distance [0-500 cm] using ultrasonic sensor
//------------------------------------------------------------------------------
int measure_distance(){
    int distance = 0;

    pwmOutTrigConfig();
    TIMER3config();
    //enable_timerA1();
    enterLPM(lpm_mode);

    if (diff > 0 && diff < 65535){
        distance = (diff/58);
    }

    disable_timerA1();

    return distance; // return distance

}

//------------------------------------------------------------------------------
//Point the ultrasonic sensor to degree p and show the degree and distance onto PC screen
//------------------------------------------------------------------------------

void servo_deg(int p){
    char lcd_print_str[4] = {'0','0','0','\0'};
    //send distance to PC
    meas_and_send_distance();
    __delay_cycles(250000);
    //send angle to PC
    calc_and_send_angle(p);

    //Print angle and distance onto LCD
    lcd_print_str[0] = telemeter_distance_str[0];
    lcd_print_str[1] = telemeter_distance_str[1];
    lcd_print_str[2] = telemeter_distance_str[2];
    lcd_init();
    lcd_puts("Distance: ");
    lcd_puts(lcd_print_str);
    lcd_puts(" cm");

    lcd_cursor2();

    lcd_print_str[0] = telemeter_angle_str[0];
    lcd_print_str[1] = telemeter_angle_str[1];
    lcd_print_str[2] = telemeter_angle_str[2];
    lcd_puts("Angle: ");
    lcd_puts(lcd_print_str);

}

//------------------------------------------------------------------------------
// Measure the distance and send to PC_SIDE
//------------------------------------------------------------------------------
void meas_and_send_distance(){
    int distance;
    int i;
    distance = measure_distance(); // measure distance
                                    // using ultrasonic sensor [0-500 cm]

     // convert distance(int) to array of chars telemeter_distance_str[] (defined in hal).

     for (i = 2; i >= 0; --i, distance /= 10)   // Use div16 (?)
     {
         telemeter_distance_str[i] = (distance % 10) + '0';      // Use div16 (?)
     }

     // send distance to PC_side
     uart_send_distance_reading();

}

//------------------------------------------------------------------------------
// Measure the LDR values and send to PC_SIDE
//------------------------------------------------------------------------------
void meas_and_send_ldr(){
    LDR(1);             // Sample LDR1 (left), updates the global ldr_value_str buffer
    uart_send_ldr_reading();   // Send value to PC

    __delay_cycles(50000);

    LDR(2);             // Sample LDR2 (right), updates the global ldr_value_str buffer
    uart_send_ldr_reading();   // Send value to PC
}



//------------------------------------------------------------------------------
// Calculate the angle and send to PC_SIDE
//------------------------------------------------------------------------------
void calc_and_send_angle(int p){
   int i;

    for (i = 2; i >= 0; --i, p /= 10)   // Use div16 (?)
         {
        telemeter_angle_str[i] = (p % 10) + '0';      // Use div16 (?)
         }

    uart_send_angle_reading();
}


//------------------------------------------------------------------------------
// LDR
//------------------------------------------------------------------------------

void LDR(int LDR_index){
    ADCsampLDRconfig();
    int sample = 0;

    int i;

    if (LDR_index == 1){
        ADCconfigLDR1();
    }
    else if (LDR_index == 2){
        ADCconfigLDR2();
    }

    enable_ADC();
    __bis_SR_register(LPM0_bits + GIE); //enter sleep
    disable_ADC();

    sample = sample_ADC();

    if (LDR_index == 1){
        ldr_sample_left = sample;
    }
    else if (LDR_index == 2){
        ldr_sample_right = sample;
        ldr_average_sample = ldr_sample_left + ldr_sample_right;
    }

    for (i = 3; i >= 0; --i, sample /= 10)     // Use div16 (?)
        {
        ldr_value_str[i] = (sample % 10) + '0';      // Use div16 (?)
        }
}


//------------------------------------------------------------------------------
//                              Scripts
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------
// Play a Script
//------------------------------------------------------------------------------
void play_script_descriptor(const FileDescriptor *desc){
    char d_string[12] = {'d',' ','=',' ','$','$',' ','[','m','s',']','\0'};
    unsigned int processed = 0;
    const char *read_ptr;
    unsigned int payload_length;
    int sleep_state_flag = 0;
    int saved_delay = d;

    if (desc == NULL){
        return;
    }

    payload_length = desc->data_length;
    if (payload_length < 2){
        return;
    }

    read_ptr = (const char *)(FS_STORAGE_BASE + desc->start_offset + desc->header_size);

    while (!sleep_state_flag && processed < payload_length){
        if ((payload_length - processed) < 2){
            break;
        }

        opcode[0] = *read_ptr++;
        opcode[1] = *read_ptr++;
        processed += 2;

        send_opcode();
        __delay_cycles(1250000);

        arg1[0] = arg1[1] = '0';
        arg2[0] = arg2[1] = '0';

        if (processed < payload_length && *read_ptr != 10){
            if ((payload_length - processed) >= 2){
                arg1[0] = *read_ptr++;
                arg1[1] = *read_ptr++;
                processed += 2;
            }

            if (processed < payload_length && *read_ptr != 10){
                if ((payload_length - processed) >= 2){
                    arg2[0] = *read_ptr++;
                    arg2[1] = *read_ptr++;
                    processed += 2;
                }
            }
        }

        if (processed < payload_length){
            read_ptr++;
            processed++;
        }

        opcode_int = atoi(opcode);
        arg1_int = (int)strtol(arg1, NULL, 16);
        arg2_int = (int)strtol(arg2, NULL, 16);

        switch (opcode_int){
        case 1:
            inc_lcd(arg1_int);
            break;

        case 2:
            dec_lcd(arg1_int);
            break;

        case 3:
            rra_lcd(arg1_int);
            break;

        case 4:
            d_string[4] = (arg1_int / 10) + '0';
            d_string[5] = (arg1_int % 10) + '0';
            lcd_clear();
            lcd_puts(d_string);
            set_delay(arg1_int);
            break;

        case 5:
            lcd_clear();
            break;

        case 6:
            move_servo(arg1_int);
            servo_deg(arg1_int);
            __delay_cycles(100000);
            break;

        case 7:
            lcd_clear();
            lcd_puts("Scanning");
            lcd_cursor2();
            lcd_puts("Environment");
            servo_scan(arg1_int, arg2_int, 1);
            break;

        case 8:
            sleep_state_flag = 1;
            break;

        default:
            break;
        }
    }

    d = saved_delay;
    TIMER2config();
}


//------------------------------------------------------------------------------
// A function to update the struct after successfully receiving a script
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------
//Count up from 0 to x with delay of d
//------------------------------------------------------------------------------
void inc_lcd(int x){
  int upcounter = 0;
  char upcounter_str[10];

  TIMER2config();
  lcd_init();
  reset_timerA0();
  disable_interrupts();
  while(upcounter <= x)
  {
        script_send_keepalive();
    timer_delay_ticks(16); // wait for configured delay
      sprintf(upcounter_str, "%d", upcounter);
      lcd_clear();
      lcd_puts(upcounter_str);      //print
      upcounter ++;
  }
  lcd_clear();
}


//------------------------------------------------------------------------------
//Count down from x to 0 with delay of d
//------------------------------------------------------------------------------
void dec_lcd(int x){
  int downcounter = x;
  char downcounter_str[10];

  TIMER2config();
  lcd_init();
  reset_timerA0();
  while(downcounter >= 0)
  {
        script_send_keepalive();
    timer_delay_ticks(16); // wait for configured delay
      sprintf(downcounter_str, "%d", downcounter);
      lcd_clear();
      lcd_puts(downcounter_str);      //print
      downcounter --;
  }
  lcd_clear();
    script_send_keepalive();
}


//------------------------------------------------------------------------------
//Rotate right onto LCD
//------------------------------------------------------------------------------

void rra_lcd(int x){
    char char_to_rotate [2] = {'0','\0'};
    char_to_rotate[0] = x + '0';
    int counter=0;
    TIMER2config();
    lcd_init();
    lcd_clear();

    while (counter < 32){
    timer_delay_ticks(16); // wait for configured delay


        lcd_cursorLeft();
        lcd_puts(" ");
        lcd_puts(char_to_rotate);


        if (counter == 15){
            lcd_cursorLeft();
            lcd_puts(" ");
            lcd_cursor2();
        }
        else if(counter == 31){
            lcd_clear();
        }
        counter++;
    }
}

//------------------------------------------------------------------------------
//Get delay time d[10 ms]
//------------------------------------------------------------------------------

void set_delay(int delay){
  d=delay;
}

//------------------------------------------------------------------------------
//                                   FLASH
//------------------------------------------------------------------------------

void flash_write_calib(int ldr_value, int addr){
    char ldr_value_byte;
    FlashConfig();
    ldr_value_byte = ldr_value >> 3;
    write_with_addr_flash_char(ldr_value_byte, addr);
}


void send_calib_arr(){
    unsigned char i;
    const unsigned int start_addr = 0x10B4;
    char * read_ptr = (char *) start_addr; // set the pointer to the start address.
    for (i=0;i<10;i++){
    calibration_buffer[i] = *read_ptr++;
    send_calib();
// __delay_cycles(100000);
    }
}

//------------------------------------------------------------------------------
//                                 QFORMAT
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------
// DIV function:
//------------------------------------------------------------------------------

void div16(int divided, int divisor, int *quotient, int *remainder) {
    *quotient = divided / divisor;
    *remainder = divided % divisor;

}

/*
//------------------------------------------------------------------------------
// DIV32 function:
//------------------------------------------------------------------------------

void div32(unsigned long divided, unsigned long divisor, unsigned long *quotient, unsigned long *remainder) {

    unsigned long R9 = 32;
    unsigned long R4 = divided;
    unsigned long R5 = 0;
    unsigned short R6 = divisor;
    unsigned short median = divisor>>1;
    unsigned long R8 = 0;
    unsigned long carry = 0;
    while (R9 > 0){
        carry = (R4 & 0x80000000) >> 31;
        R4 = (R4<<1);
        R5 = (R5<<1);
        R5 |= carry;

        if (R5 < R6){
            R8 = (R8<<1);
        }
        else{
            R5 -= R6;
            carry = 1;
            R8 = (R8<<1);
            R8 |= carry;
        }
        R9--;
    }

    if(R5>median){
        R8++;
    }
    *quotient = R8;
    *remainder = R5;
}

//------------------------------------------------------------------------------
// MUL function:
//------------------------------------------------------------------------------

void mul(signed short X, signed short Y, unsigned long * result){
    unsigned short R8=1;
    unsigned long temp=0;
    unsigned short R4 = X;
    unsigned short R5 = Y;
    unsigned short R6=0;
    unsigned long R7=0;
    unsigned short carry = 0;
    while (R8!=0){
        if(R8 & R5){
            R7 += R4;
        }
        carry = R7 & 0x1;
        R6 = R6 >> 1;
        R6 = R6 | (carry<<15);
        R7 = R7 >> 1;
        R8 = R8<<1;
    }
    R7 = R7 <<16;
    temp = (unsigned long)R6;
    *result = R7 + temp;
}


*/
