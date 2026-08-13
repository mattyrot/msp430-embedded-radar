/*******************************************
Final Lab
Submitted by: Matty Rotman and Hagai Josef

*******************************************/
#include  "..\header\halGPIO.h"     // private library - HAL layer
//#include  "..\header\app.h"         // private library - APP layer
#include <stdio.h>
#include <stdlib.h>
#include <string.h>


// General variables
enum FSMstate state;
enum SYSmode lpm_mode;

// Sending Calibration Array
int calibration_tx_active = 0;
int calibration_tx_index = 0;
char calibration_buffer[11] = {'0','0','0','0','0','0','0','0','0','0','\n'};


// Variables used for Object detector function
enum FSM_object_detector object_detector_state;

// Variables used for telemeter function
enum FSM_telemeter telemeter_state;
int telemeter_angle_pending = 0;
char telemeter_angle_str[4] = {'0','0','0','\n'}; // in deg
int telemeter_angle_index = 0;
int telemeter_angle_value = 0;
int telemeter_tx_mode = 0;
int telemeter_tx_index = 0;
int telemeter_distance_str[4] = {'0','0','0','\n'};    // in cm

// Variables used for Light Detector function
enum FSM_light_detector light_detector_state;
char ldr_value_str[5] = {'0','0','0','0','\n'}; // up to 1023, will be translated in python to x.xx [v]
int ldr_tx_index = 0;
int calibration_slot_index = 0;
int ldr_tx_active = 0;
int ldr_average_sample = 0;
int ldr_sample_left = 0;
int ldr_sample_right = 0;


// Variables used for Light & Object Detector function
enum FSM_light_object_detector state_light_object_detector;

enum FSM_script state_script;
char *Flash_ptr;                          // Flash pointer
char opcode [3] = {'0','0','\n'};
char   arg1 [3] = {'0','0','\n'};
char   arg2 [3] = {'0','0','\n'};
int  opcode_int = 0;
int    arg1_int = 0;
int    arg2_int = 0;

unsigned char file_list_active = 0;
unsigned char file_view_active = 0;
FileListAction file_list_action = file_list_action_none;
FileViewAction file_view_action = file_view_action_none;

FileRxState file_rx_state = file_rx_idle;
FileType file_rx_target_type = FILE_TYPE_NONE;
unsigned char file_rx_name_length = 0;
char file_rx_name[FS_FILE_NAME_MAX_LEN] = {0};
unsigned int file_rx_expected_length = 0;
unsigned int file_rx_received = 0;
unsigned int file_rx_payload_address = 0;
unsigned char file_rx_entry_index = 0;
unsigned int file_rx_header_size = 0;
unsigned char file_rx_complete = 0;
unsigned char file_rx_error = 0;

unsigned int file_rx_start_offset = 0;
static unsigned char file_rx_name_index = 0;
static unsigned char file_rx_chunk[16];
unsigned char file_rx_chunk_count = 0;
unsigned int file_rx_write_address = 0;
unsigned char file_execute_dir_index = 0xFF;
unsigned char file_execute_pending = 0;
unsigned char file_directory_request = 0;

// Variables used for the measuring distance
int capture_index=0;
int echo_arr [2];
int diff;

// Variable used for the delay timer
int timer_counter = 0;
unsigned int timer_target = 16;
unsigned char timer_delay_done = 0;



void sysConfig(void){ 
	GPIOconfig();
	commConfig();
    lcd_init();
}


// Drive the servo by applying the requested pulse width counts to Timer1 PWM.
void servo_apply_pulse_width(int freq){
    Timer_1_CCR0 = (int) 20000;
    Timer_1_CCR2 = (int) freq;                 // PWM Duty Cycle
                                 // Min=200,
                                 //Max = 2350 (180 deg) or 2600 (190 deg)
    Timer_1_CCTL2=OUTMOD_7;                    //pwm mode

    Timer_1_CTL =  MC_1 +Timer_1_SSEL2 ;       //Continious up CCR0 + SMCLK
}


void pwmOutTrigConfig(){
      Timer_2_CCR0 = 65535;                      // Counts up to 65535 (period for PWM) , one cycle one usec (clock is 1MHz)
      Timer_2_CCR1 = 10;                         // Duty cycle A=10 (usec) for trigger
      Timer_2_CCTL1 = OUTMOD_7;                  //pwm mode
      Timer_2_CTL =  MC_1 +Timer_2_SSEL2 ;       //Continious up CCR0 + SMCLK
}



//******************************************************************
//                      send a command to the LCD
//******************************************************************
void lcd_cmd(unsigned char c){
  
	LCD_WAIT; // may check LCD busy flag, or just delay a little, depending on lcd.h

	if (LCD_MODE == FOURBIT_MODE)
	{
		LCD_DATA_WRITE &= ~OUTPUT_DATA;// clear bits before new write
                LCD_DATA_WRITE |= ((c >> 4) & 0x0F) << LCD_DATA_OFFSET;
		lcd_strobe();
                LCD_DATA_WRITE &= ~OUTPUT_DATA;
    		LCD_DATA_WRITE |= (c & (0x0F)) << LCD_DATA_OFFSET;
		lcd_strobe();
	}
	else
	{
		LCD_DATA_WRITE = c;
		lcd_strobe();
	}
}
//******************************************************************
//                      send data to the LCD
//******************************************************************
void lcd_data(unsigned char c){
        
	LCD_WAIT; // may check LCD busy flag, or just delay a little, depending on lcd.h

	LCD_DATA_WRITE &= ~OUTPUT_DATA;       
	LCD_RS(1);
	if (LCD_MODE == FOURBIT_MODE)
	{
    		LCD_DATA_WRITE &= ~OUTPUT_DATA;
                LCD_DATA_WRITE |= ((c >> 4) & 0x0F) << LCD_DATA_OFFSET;  
		lcd_strobe();		
                LCD_DATA_WRITE &= (0xF0 << LCD_DATA_OFFSET) | (0xF0 >> 8 - LCD_DATA_OFFSET);
                LCD_DATA_WRITE &= ~OUTPUT_DATA;
		LCD_DATA_WRITE |= (c & 0x0F) << LCD_DATA_OFFSET; 
		lcd_strobe();
	}
	else
	{
		LCD_DATA_WRITE = c;
		lcd_strobe();
	}
          
	LCD_RS(0);   
}

//******************************************************************
//                      initialize the LCD
//******************************************************************

void lcd_init(){
  
	char init_value;
    
        P2SEL &= 0xD5; // 11010101 clear bits p2.5, p2.3, p2.1
        
	if (LCD_MODE == FOURBIT_MODE) init_value = 0x3 << LCD_DATA_OFFSET;
        else init_value = 0x3F;
	
	LCD_RS_DIR(OUTPUT_PIN);
	LCD_EN_DIR(OUTPUT_PIN);
	LCD_RW_DIR(OUTPUT_PIN);
    LCD_DATA_DIR |= OUTPUT_DATA;
    LCD_RS(0);
	LCD_EN(0);
	LCD_RW(0);
        
	DelayMs(15);
    LCD_DATA_WRITE &= ~OUTPUT_DATA;
	LCD_DATA_WRITE |= init_value;
	lcd_strobe();
	DelayMs(5);
    LCD_DATA_WRITE &= ~OUTPUT_DATA;
	LCD_DATA_WRITE |= init_value;
	lcd_strobe();
	DelayUs(200);
    LCD_DATA_WRITE &= ~OUTPUT_DATA;
	LCD_DATA_WRITE |= init_value;
	lcd_strobe();
	
	if (LCD_MODE == FOURBIT_MODE){
		LCD_WAIT; // may check LCD busy flag, or just delay a little, depending on lcd.h
        LCD_DATA_WRITE &= ~OUTPUT_DATA;
		LCD_DATA_WRITE |= 0x2 << LCD_DATA_OFFSET; // Set 4-bit mode
		lcd_strobe();
		lcd_cmd(0x28); // Function Set
	}
        else lcd_cmd(0x3C); // 8bit,two lines,5x10 dots 
	
	lcd_cmd(0xF); //Display On, Cursor On, Cursor Blink
	lcd_cmd(0x1); //Display Clear
	lcd_cmd(0x6); //Entry Mode
	lcd_cmd(0x80); //Initialize DDRAM address to zero
}

//******************************************************************
//                      lcd strobe functions
//******************************************************************
void lcd_strobe(){
  LCD_EN(1);
  asm("Nop");
  asm("nop");
  LCD_EN(0);
}

//******************************************************************
//                      lcd move cursor functions
//******************************************************************
void lcd_cursor2(){
    lcd_cmd(0xC0);
}

void lcd_cursorLeft(){
    lcd_cmd(0x10);
}

//------------------------------------------------------------------------------
// write a string of chars to the LCD
//------------------------------------------------------------------------------
void lcd_puts(const char * s){

    while(*s)
        lcd_data(*s++);
}




//---------------------------------------------------------------------
//            Polling based Delay function
//---------------------------------------------------------------------
void delay(unsigned int t){  // t[msec]
    unsigned int i;
	for(i=t; i>0; i--);
}


//---------------------------------------------------------------------
//            Delay usec functions
//---------------------------------------------------------------------
void DelayUs(unsigned int cnt){

    unsigned char i;
        for(i=cnt ; i>0 ; i--) asm("nOp"); // tha command asm("nop") takes raphly 1usec

}
//---------------------------------------------------------------------
//           Delay msec functions
//---------------------------------------------------------------------
void DelayMs(unsigned int cnt){

    unsigned char i;
        for(i=cnt ; i>0 ; i--) DelayUs(1000);
        // the command asm("nop") takes roughly 1usec

}



void flash_erase_segment(unsigned int addr){
    char *segment = (char *)SEG_BASE(addr);
    FlashConfig();
    FCTL3 = FWKEY;
    FCTL1 = FWKEY + ERASE;
    *segment = 0; // dummy write to trigger erase
    FCTL1 = FWKEY;
    FCTL3 = FWKEY + LOCK;
}

void flash_write_bytes(unsigned int addr, const char *data, unsigned int length){
    if (data == NULL || length == 0){
        return;
    }

    FlashConfig();
    char *ptr = (char *)addr;
    FCTL3 = FWKEY;
    FCTL1 = FWKEY + WRT;

    while(length--){
        *ptr++ = *data++;
    }

    FCTL1 = FWKEY;
    FCTL3 = FWKEY + LOCK;
}

void flash_write_word(unsigned int addr, unsigned int value){
    char bytes[2];
    bytes[0] = (char)(value & 0xFF);
    bytes[1] = (char)((value >> 8) & 0xFF);
    flash_write_bytes(addr, bytes, 2);
}

unsigned int flash_read_word(unsigned int addr){
    const unsigned char *ptr = (const unsigned char *)addr;
    return (unsigned int)ptr[0] | ((unsigned int)ptr[1] << 8);
}

void disable_flash_write(){
    FCTL1 = FWKEY;                            // Clear WRT bit
    FCTL3 = FWKEY + LOCK;                     // Set LOCK bit
}

void write_with_addr_flash_char(char value, int addr){

    Flash_ptr = (char *) addr;
    FCTL1 = FWKEY;                      // Set WRT bit for write operation
    FCTL3 = FWKEY;                            // Clear Lock bit
    FCTL1 = FWKEY + WRT;                      // Set WRT bit for write operation

    *Flash_ptr = (char)value;
}





//---------------------------------------------------------------------
//            Enter from LPM0 mode
//---------------------------------------------------------------------
void enterLPM(unsigned char LPM_level){
	if (LPM_level == 0x00) 
	  _BIS_SR(LPM0_bits + GIE);     /* Enter Low Power Mode 0 */
        else if(LPM_level == 0x01) 
	  _BIS_SR(LPM1_bits + GIE);     /* Enter Low Power Mode 1 */
        else if(LPM_level == 0x02) 
	  _BIS_SR(LPM2_bits + GIE);     /* Enter Low Power Mode 2 */
        else if(LPM_level == 0x03)
	  _BIS_SR(LPM3_bits + GIE);     /* Enter Low Power Mode 3 */
        else if(LPM_level == 0x04) 
	  _BIS_SR(LPM4_bits + GIE);     /* Enter Low Power Mode 4 */
}

//---------------------------------------------------------------------
//                        Enable interrupts
//---------------------------------------------------------------------
void enable_interrupts(){
  _BIS_SR(GIE);
}
//---------------------------------------------------------------------
//                       Disable interrupts
//---------------------------------------------------------------------
void disable_interrupts(){
  _BIC_SR(GIE);
}


//---------------------------------------------------------------------
//                          Timer1 - Timer A1
//---------------------------------------------------------------------
void enable_timerA1(){
    Timer_1_CCTL1 |=  CCIE;          // Timer A1 CCR2 interrupt enable
}

void disable_timerA1(){
    Timer_1_CTL   &= ~Timer_1_IE;    // TA1CTL interrupt disable
    Timer_1_CCTL1 &= ~CCIE;          // Timer A1 CCR1 interrupt disable
    Timer_1_CCTL2 &= ~CCIE;          // Timer A1 CCR2 interrupt disable 
    Timer_1_CCTL2=OUTMOD_5;                  //reset PWM mode

}

void reset_timerA1(){
    Timer_1_CTL   |= Timer_1_CLR;    // Timer A1 counter clear
    //TBR = 0x00;
}


//---------------------------------------------------------------------
//                           Timer2 - Timer A0
//---------------------------------------------------------------------
void enable_timerA0(){
    timer_counter = 0;
    timer_delay_done = 0;
    Timer_2_CCTL0 &= ~CCIFG;         // clear pending interrupt flag
    Timer_2_CTL   |= Timer_2_CLR;    // reset timer counter
    Timer_2_CCTL0 |=  CCIE;          // Timer A0 CCR0 interrupt enable
}

void disable_timerA0(){
    Timer_2_CCTL0 &= ~CCIE;          // Timer A0 CCR0 interrupt disable
    Timer_2_CCTL0 &= ~CCIFG;         // clear flag to avoid spurious wakeups
}

void timer_delay_ticks(unsigned int ticks){
    timer_target = (ticks == 0) ? 1 : ticks;
    enable_timerA0();
    while (!timer_delay_done){
        enterLPM(lpm_mode);
    }
    disable_timerA0();
}

void reset_timerA0(){
    Timer_2_CTL   |= TACLR;          // Timer A0 counter clear
}

//---------------------------------------------------------------------
//                              ADC
//---------------------------------------------------------------------

void enable_ADC(){
 Adc_CTL0 |= Adc_ON + ENC + ADC_SC ; // interrupt enabled
 Adc_CTL0 |= Adc_IE;
}

void disable_ADC(){
   Adc_CTL0 &= ~ENC ;
   Adc_CTL0 &= ~Adc_ON ;             // adc off
   Adc_CTL0 &= ~ADC_SC ;
   Adc_CTL0 &= ~ADC10IE;
}

unsigned int sample_ADC(){
    return (unsigned int)Adc_Mem;    // voltage from ADC
}

void ADCconfigLDR1(){
    Adc_CTL1 = INCH_0+Adc_SSEL_3;    // Input channel A0 (p1.0) + SMCLK
}

void ADCconfigLDR2(){
    Adc_CTL1 = INCH_3+Adc_SSEL_3;    // Input channel A3 (p1.3) + SMCLK
}


//---------------------------------------------------------------------
//           Send telemeter distance string
//---------------------------------------------------------------------
void uart_send_distance_reading(){
    telemeter_tx_mode = 1;
    telemeter_tx_index = 0;
    IE2 |= UCA0TXIE;
    UCA0TXBUF = telemeter_distance_str[telemeter_tx_index];
}

//---------------------------------------------------------------------
//           Send telemeter angle string
//---------------------------------------------------------------------
void uart_send_angle_reading(){
    telemeter_tx_mode = 2;
    telemeter_tx_index = 0;
    IE2 |= UCA0TXIE;
    UCA0TXBUF = telemeter_angle_str[telemeter_tx_index];
}

//---------------------------------------------------------------------
//            Send LDR value string
//---------------------------------------------------------------------
void uart_send_ldr_reading(){
    ldr_tx_active = 1;
    ldr_tx_index = 0;
    IE2 |= UCA0TXIE;
    UCA0TXBUF = ldr_value_str[ldr_tx_index];
}

//---------------------------------------------------------------------
//           Send opcode char
//---------------------------------------------------------------------
void send_opcode(){
    IE2 |= UCA0TXIE;
    UCA0TXBUF = opcode[1];
}

//------------------------------------------------------------------------------
// Send Char from the MSP to the PC_side
//------------------------------------------------------------------------------

void send_char(char a){
  IE2 |= UCA0TXIE;                       // Enable USCI_A0 TX interrupt
  UCA0TXBUF = a;                         // TX  character
}

void send_char_blocking(char a){
        while (!(IFG2 & UCA0TXIFG)){
                /* wait for previous transmission to complete */
        }
        UCA0TXBUF = a;
}


void send_calib(){
    calibration_tx_active = 1;
    calibration_tx_index = 0;
    IE2 |= UCA0TXIE;
    UCA0TXBUF = calibration_buffer[calibration_tx_index];
}





//*********************************************************************
//            Port1 Interrupt Service Routine
//*********************************************************************
#pragma vector=PORT2_VECTOR
  __interrupt void PBs_handler(void){
	delay(debounceVal);
//---------------------------------------------------------------------
//            selector of transition between states
//---------------------------------------------------------------------
	    if(PBsArrIntPend & PB0){
                    PBsArrIntPend &= ~PB0;
            if (file_list_active){
                file_list_action = file_list_action_next;
            } else if (file_view_active){
                file_view_action = file_view_action_scroll;
            }
            __bic_SR_register_on_exit(LPM0_bits); //out from sleep
                }

	    if(PBsArrIntPend & PB1){
                    PBsArrIntPend &= ~PB1;
            if (file_list_active){
                file_list_action = file_list_action_select;
            } else if (file_view_active){
                file_view_action = file_view_action_exit;
            }
            __bic_SR_register_on_exit(LPM0_bits);
                }
//---------------------------------------------------------------------
//            Exit from a given LPM 
//---------------------------------------------------------------------	
        switch(lpm_mode){
		case mode0:
             LPM0_EXIT; // must be called from ISR only
             break;
		 
		case mode1:
             LPM1_EXIT; // must be called from ISR only
             break;
		 
		case mode2:
             LPM2_EXIT; // must be called from ISR only
             break;
                 
        case mode3:
             LPM3_EXIT; // must be called from ISR only
             break;
                 
        case mode4:
             LPM4_EXIT; // must be called from ISR only
             break;
	}     
}
 

//********************************************************************
//            Timer 1 Interrupt Service Routine
//********************************************************************



#pragma vector=PWM_LDR_or_Echo
 __interrupt void Timer_1_ISR(void){

    if (ISR_FLAG==0){
      Timer_1_CTL   &= ~Timer_1_IFG;            // turn off flag
      __bic_SR_register_on_exit(LPM0_bits);     // out from sleep (+GIE?)
    }
    else{                                       // ECHO input capture
        echo_arr[capture_index] = (int)Timer_1_CCR1;
        capture_index += 1;
        Timer_1_CCTL1 &= ~CCIFG;
        Timer_1_CTL   &= ~Timer_1_IFG;          //turn off flag
        if(capture_index==2){
         diff = echo_arr[1]-echo_arr[0];
         capture_index=0;
         __bic_SR_register_on_exit(LPM0_bits);  //out from sleep
        }
    }
 }


//*********************************************************************
//            Timer 2 Interrupt Service Routine
//*********************************************************************
#pragma vector=delayD
 __interrupt void Timer_2_ISR(void){
     // DelayD
     if ((unsigned int)(timer_counter + 1) >= timer_target){
         timer_counter = 0;
         timer_delay_done = 1;
         __bic_SR_register_on_exit(LPM0_bits); //out from sleep (+GIE?)
     } else {
         timer_counter++;
     }

 }

//*******************************************************************
//            ADC Interrupt Service Rotine
//*******************************************************************

  #pragma vector=ADC_Int_Vec
  __interrupt void adc_inter(void){  
  __bic_SR_register_on_exit(LPM0_bits);//out from sleep (+GIE?)
  }


//*******************************************************************
//            UART Interrupt Service Rotine
//*******************************************************************

//-------------------------------------------------------------------
//                        Transmit (TX)
//-------------------------------------------------------------------

#if defined(__TI_COMPILER_VERSION__) || defined(__IAR_SYSTEMS_ICC__)
#pragma vector=USCIAB0TX_VECTOR
__interrupt void USCI0TX_ISR(void)
#elif defined(__GNUC__)
void __attribute__ ((interrupt(USCIAB0TX_VECTOR))) USCI0TX_ISR (void)
#else
#error Compiler not supported!
#endif
{
        // send distance from telemeter to PC_side
        if(telemeter_tx_mode == 1){
            UCA0TXBUF = telemeter_distance_str[telemeter_tx_index++];
            if (telemeter_distance_str[telemeter_tx_index-1] == '\n'){           // TX over?
                IE2 &= ~UCA0TXIE;                       // Disable USCI_A0 TX interrupt
                telemeter_tx_mode = 0;
            }
        }
        // send angle from telemeter to PC_side
        else if(telemeter_tx_mode == 2){
            UCA0TXBUF = telemeter_angle_str[telemeter_tx_index++];
            if (telemeter_angle_str[telemeter_tx_index-1] == '\n'){           // TX over?
                IE2 &= ~UCA0TXIE;                       // Disable USCI_A0 TX interrupt
                telemeter_tx_mode = 0;
            }
        }
        // send LDR value to PC_side
        else if(ldr_tx_active == 1){
            UCA0TXBUF = ldr_value_str[ldr_tx_index++];
            if (ldr_value_str[ldr_tx_index-1] == '\n'){           // TX over?
                IE2 &= ~UCA0TXIE;                       // Disable USCI_A0 TX interrupt
                ldr_tx_active = 0;
            }
        }

        else if(calibration_tx_active == 1){
                    UCA0TXBUF = calibration_buffer[calibration_tx_index++];
                    if (calibration_buffer[calibration_tx_index-1] == '\n'){           // TX over?
                        IE2 &= ~UCA0TXIE;                       // Disable USCI_A0 TX interrupt
                        calibration_tx_active = 0;
                    }
                }

        else{
            IE2 &= ~UCA0TXIE;                       // Disable USCI_A0 TX interrupt
        }

}


//-------------------------------------------------------------------
//                        Receive (RX)
//-------------------------------------------------------------------
#if defined(__TI_COMPILER_VERSION__) || defined(__IAR_SYSTEMS_ICC__)
#pragma vector=USCIAB0RX_VECTOR
__interrupt void USCI0RX_ISR(void)
#elif defined(__GNUC__)
void __attribute__ ((interrupt(USCIAB0RX_VECTOR))) USCI0RX_ISR (void)
#else
#error Compiler not supported!
#endif
{
    unsigned char incoming = UCA0RXBUF;

    if (telemeter_angle_pending == 1){
        telemeter_angle_str[telemeter_angle_index++] = incoming;
        if (telemeter_angle_index == 3){
            telemeter_angle_pending = 0;
            __bic_SR_register_on_exit(LPM0_bits);
        }
        return;
    }

    if (file_execute_pending){
        file_execute_dir_index = incoming;
        file_execute_pending = 0;
        state_script = script_execute;
        __bic_SR_register_on_exit(LPM0_bits);
        return;
    }

    if (file_rx_state != file_rx_idle){
        switch (file_rx_state){
        case file_rx_wait_type:
            if (incoming == 'T' || incoming == 'S'){
                file_rx_target_type = (incoming == 'T') ? FILE_TYPE_TEXT : FILE_TYPE_SCRIPT;
                state_script = (incoming == 'T') ? script_receive_text : script_receive_script;
                file_rx_state = file_rx_wait_name_len;
                send_char((incoming == 'T') ? 't' : 's');
            } else {
                file_rx_error = 1;
                file_rx_state = file_rx_idle;
                send_char('E');
            }
            return;

        case file_rx_wait_name_len:
            if (incoming == 0){
                file_rx_name_length = 1;
            } else if (incoming >= FS_FILE_NAME_MAX_LEN){
                file_rx_name_length = FS_FILE_NAME_MAX_LEN - 1;
            } else {
                file_rx_name_length = incoming;
            }
            file_rx_name_index = 0;
            memset(file_rx_name, 0, sizeof(file_rx_name));
            file_rx_state = file_rx_receive_name;
            return;

        case file_rx_receive_name:
            if (file_rx_name_index < (FS_FILE_NAME_MAX_LEN - 1)){
                file_rx_name[file_rx_name_index++] = incoming;
            }
            if (file_rx_name_index >= file_rx_name_length){
                file_rx_name[file_rx_name_index] = '\0';
                file_rx_state = file_rx_wait_len_low;
            }
            return;

        case file_rx_wait_len_low:
            file_rx_expected_length = incoming;
            file_rx_state = file_rx_wait_len_high;
            return;

        case file_rx_wait_len_high:
            file_rx_expected_length |= ((unsigned int)incoming) << 8;
            file_rx_received = 0;
            file_rx_chunk_count = 0;
            file_rx_state = file_rx_allocate_region;
            __bic_SR_register_on_exit(LPM0_bits);
            return;

        case file_rx_receive_payload:
            file_rx_chunk[file_rx_chunk_count++] = incoming;
            file_rx_received++;
            if (file_rx_chunk_count == sizeof(file_rx_chunk) || file_rx_received == file_rx_expected_length){
                flash_write_bytes(file_rx_write_address, (const char *)file_rx_chunk, file_rx_chunk_count);
                file_rx_write_address += file_rx_chunk_count;
                file_rx_chunk_count = 0;
            }
            if (file_rx_received >= file_rx_expected_length){
                file_rx_complete = 1;
                file_rx_state = file_rx_idle;
                __bic_SR_register_on_exit(LPM0_bits);
            }
            return;

        case file_rx_allocate_region:
        default:
            file_rx_error = 1;
            file_rx_state = file_rx_idle;
            send_char('E');
            return;
        }
    }

    switch(incoming){
        case 'Q':
            exit(0);
            break;

        case '0':
            state = state0;
            break;

        case '1':
            state = state1;
            break;

        case '2':
            state = state2;
            break;

        case '3':
            state = state3;
            break;

        case '4':
            state = state4;
            break;

        case '5':
            state = state5;
            state_script = script_idle;
            break;

        case 'T':
            telemeter_angle_pending = 1;
            telemeter_angle_index = 0;
            telemeter_state = tele_action;
            break;

        case 'M':
            telemeter_state = tele_sleep;
            break;

        case 'S':
            object_detector_state = detector_action;
            break;

        case 'J':
            light_detector_state = light_calibrate;
            break;

        case 'K':
            light_detector_state = light_scan;
            break;

        case 'X':
            state_light_object_detector = light_object_scan;
            break;

        case 'Z':
            state = state6;
            break;

        case 'N':
            if (file_rx_state == file_rx_idle){
                file_rx_state = file_rx_wait_type;
                file_rx_target_type = FILE_TYPE_NONE;
                file_rx_expected_length = 0;
                file_rx_received = 0;
                file_rx_name_length = 0;
                file_rx_name_index = 0;
                file_rx_chunk_count = 0;
                file_rx_complete = 0;
                file_rx_error = 0;
                file_rx_entry_index = 0;
                file_rx_header_size = 0;
                send_char('n');
                __bic_SR_register_on_exit(LPM0_bits);
            }
            break;

        case 'P':
            file_execute_pending = 1;
            send_char('p');
            __bic_SR_register_on_exit(LPM0_bits);
            break;

        case 'L':
            state = state5;
            state_script = script_idle;
            file_directory_request = 1;
            send_char('l');
            __bic_SR_register_on_exit(LPM0_bits);
            break;

        case '$':
        case '\n':
        case '\r':
            break;

        default:
            lcd_init();
            lcd_puts("ERROR");
            break;
    }
    LPM0_EXIT;
}



