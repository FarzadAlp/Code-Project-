
  /*
  Project: Smart Weather Station
  -------------------------------------------------------------------
  Controller: PIC16F877A @ 20MHz
  Compiler:   XC8*/

/*Group L*/
/*Group Leader: Farzad Alipour Id:64210050*/
/*Marwan Khaled Ali Id: 62200104*/
/*Musab Almazaydeh Id: 62220014*/



  /*Description:
  This system monitors Temperature (LM35), Humidity (DHT11), and Light (LDR).
  It logs data to internal EEPROM only when values change.
  It automates a Fan (for heat) and a Lamp (for darkness).*/


#include <xc.h>
#include <stdio.h>

// System Frequency (Required for __delay macros)
#define _XTAL_FREQ 20000000


// We define these pointers manually to ensure direct access to
// the hardware registers, bypassing potential compiler abstractions.
#define MY_EEADR   (*(volatile unsigned char *)0x10D) // Address Register
#define MY_EEDATA  (*(volatile unsigned char *)0x10C) // Data Register
#define MY_EECON1  (*(volatile unsigned char *)0x18C) // Control Register 1
#define MY_EECON2  (*(volatile unsigned char *)0x18D) // Control Register 2
#define MY_INTCON  (*(volatile unsigned char *)0x00B) // Interrupt Control


// === CONFIGURATION BITS ===
#pragma config FOSC = HS, WDTE = OFF, PWRTE = ON, BOREN = OFF, LVP = OFF, CPD = OFF, WRT = OFF, CP = OFF



// --- Analog Sensors ---
#define LM35_PIN      0
#define LDR_PIN       1

// --- Digital Sensors ---
#define DHT11_PIN     RB0
#define DHT11_DIR     TRISB0

// --- User Inputs (Buttons) ---
#define BTN_UPDATE    RB1
#define BTN_UPD_DIR   TRISB1

#define BTN_LAST10    RB2
#define BTN_L10_DIR   TRISB2

// --- Actuators & Indicators ---
#define LED1          RC0
#define LED2          RC1
#define LAMP          RD6
#define FAN           RD7

// --- LCD Display (4-Bit Mode) ---
#define RS RD4
#define EN RD5
#define D4 RD0
#define D5 RD1
#define D6 RD2
#define D7 RD3


// LCD DRIVER (4-Bit Mode)
// Sends a byte to the LCD by splitting it into two 4-bit "nibbles"
void LCD_Port(unsigned char cmd) {
    // 1. Send High Nibble (Upper 4 bits)
    D4 = (cmd >> 4) & 1; D5 = (cmd >> 5) & 1; D6 = (cmd >> 6) & 1; D7 = (cmd >> 7) & 1;
    EN = 1; __delay_us(100); EN = 0;

    // 2. Send Low Nibble (Lower 4 bits)
    D4 = (cmd >> 0) & 1; D5 = (cmd >> 1) & 1; D6 = (cmd >> 2) & 1; D7 = (cmd >> 3) & 1;
    EN = 1; __delay_us(100); EN = 0;

    __delay_ms(2);
}

void LCD_Cmd(unsigned char cmd) { RS = 0; LCD_Port(cmd); }
void LCD_Char(char data) { RS = 1; LCD_Port(data); }
void LCD_Str(char *str) { while(*str) LCD_Char(*str++); }

// Initialize LCD: 2 Lines, 5x7 Matrix, 4-Bit Mode
void LCD_Init() { LCD_Cmd(0x02); LCD_Cmd(0x28); LCD_Cmd(0x0C); LCD_Cmd(0x01); }


// === EEPROM DRIVER (Memory) ===
void EEPROM_Write(unsigned char addr, unsigned char data) {
    MY_EEADR = addr;
    MY_EEDATA = data;

    MY_EECON1 &= 0x7F;
    MY_EECON1 |= 0x04;

    MY_INTCON &= 0x7F; // Disable Interrupts (CRITICAL SAFETY)

    // Unlock Sequence (Required by Datasheet)
    MY_EECON2 = 0x55;
    MY_EECON2 = 0xAA;


    MY_EECON1 |= 0x02; // Start Write
    MY_INTCON |= 0x80; // Re-enable Interrupts

    while(MY_EECON1 & 0x02);
    MY_EECON1 &= 0xFB; //
}

unsigned char EEPROM_Read(unsigned char addr) {
    MY_EEADR = addr;   // Set address
    MY_EECON1 &= 0x7F; // Select Data Memory
    MY_EECON1 |= 0x01; // Start Read
    return MY_EEDATA;  // Return Data
}


// === ADC DRIVER (Analog to Digital) ===
void ADC_Init() {
    ADCON0 = 0x41;
    ADCON1 = 0x82;
}

unsigned int ADC_Read(unsigned char channel) {
    ADCON0 &= 0xC5;
    ADCON0 |= (channel << 3);
    __delay_ms(2);
    GO_nDONE = 1;
    while(GO_nDONE);
    return ((unsigned int)ADRESH << 8) + ADRESL;
}


// === I2C DRIVER (RTC Communication) ===
void I2C_Init(const unsigned long c) {
    SSPCON = 0b00101000;
    SSPCON2 = 0;
    SSPADD = (_XTAL_FREQ/(4*c))-1;
    SSPSTAT = 0;
    TRISC3 = 1; TRISC4 = 1;
}

// *** ANTI-FREEZE WAIT ***
// If the I2C bus gets stuck due to noise, this loop breaks
// after ~5ms instead of freezing the whole system forever.
void I2C_Wait() {
    unsigned int timeout = 0;
    while ((SSPSTAT & 0x04) || (SSPCON2 & 0x1F)) {
        timeout++;
        if(timeout > 5000) break; // Safety Exit
    }
}

void I2C_Start() { I2C_Wait(); SEN = 1; }
void I2C_RepeatedStart() { I2C_Wait(); RSEN = 1; }
void I2C_Stop() { I2C_Wait(); PEN = 1; }
void I2C_Write(unsigned char data) { I2C_Wait(); SSPBUF = data; }

unsigned char I2C_Read(unsigned char ack) {
    unsigned char temp;
    I2C_Wait(); RCEN = 1; // Enable Receive
    I2C_Wait(); temp = SSPBUF; // Read Buffer
    I2C_Wait(); ACKDT = (ack)?0:1; ACKEN = 1; // Send Ack/Nack
    return temp;
}

// Helper: Converts BCD (RTC format) to Decimal (Human format)
unsigned char BCDtoDecimal(unsigned char bcd) { return ((bcd >> 4) * 10) + (bcd & 0x0F); }


// === UART DRIVER (Serial / PC Communication) ===
void UART_Init() {
    TRISC6 = 0; TRISC7 = 1; 
    SPBRG = 129; // Baud Rate 9600
    TXSTA = 0x24;
    RCSTA = 0x90;
}

void UART_Write(char data) {
    while(!TRMT); // Wait for buffer empty
    TXREG = data; // Send char
}
void UART_Write_Text(char *text) { for(int i=0; text[i]!='\0'; i++) UART_Write(text[i]); }


//DHT11 DRIVER (Humidity Sensor) 
//Checks for the sensor's signal (Low 80us -> High 80us)
unsigned char DHT11_CheckResponse() {
    __delay_us(40);
    if (DHT11_PIN == 0) {
        __delay_us(80);
        if (DHT11_PIN == 1) {
            __delay_us(40);
            return 1; // Response OK
        }
    }
    return 0; // No Response
}

unsigned char DHT11_ReadByte() {
    unsigned char i, dat = 0;
    unsigned int timeout;

    for (i = 0; i < 8; i++) {
        // Wait for Start of Bit (Line goes High)
        timeout = 0;
        while (DHT11_PIN == 0) {
            timeout++;
            if(timeout > 500) return 0; 
        }

        __delay_us(30); // Measure pulse width

        
        if (DHT11_PIN == 1) dat |= (1 << (7 - i));

      
        timeout = 0;
        while (DHT11_PIN == 1) {
            timeout++;
            if(timeout > 500) return 0; 
        }
    }
    return dat;
}


//MAIN APPLICATION
void main(void) {
    //Variable Declarations 
    char buffer[80]; char lcd_buff[16];
    unsigned char hum, sec, min, hour;
    unsigned int ldr_raw, temp_adc;
    unsigned char temp_c, light_pct;

    // Change detection Logic
    unsigned char prev_temp = 0;
    unsigned char prev_hum = 0;

    // Circular Buffer Pointers
    unsigned char eeprom_ptr = 0;   
    unsigned char bookmark_ptr = 0; 
    unsigned char buffer_full = 0;  

    unsigned long temp_sum = 0;

    //Port Configuration
    TRISD = 0x00; TRISA = 0xFF; TRISC0 = 0; TRISC1 = 0; TRISC2 = 0;
    BTN_UPD_DIR = 1; // Button Input
    BTN_L10_DIR = 1; // Button Input

    LED1 = 0; LED2 = 0; LAMP = 0; FAN = 0; // Reset Outputs

    //Module Initialization
    ADC_Init(); LCD_Init(); UART_Init(); I2C_Init(100000);

    //Startup Animation
    LCD_Cmd(0x01); LCD_Str("System Init...");
    LED1 = 1; LED2 = 1; LAMP = 1; FAN = 1; 
    __delay_ms(500);
    LED1 = 0; LED2 = 0; LAMP = 0; FAN = 0;

    //Wipe EEPROM (Clean Start)
    UART_Write_Text("\r\n[SYSTEM] Wiping EEPROM...\r\n");
    for(int i=0; i<45; i++) { EEPROM_Write(i, 0xFF); }
    UART_Write_Text("[SYSTEM] Clean Start. Ready.\r\n\r\n");

    LCD_Cmd(0x01);

    
    while(1) {

       
        // === BUTTON 1: FETCH NEW LOGS (Incremental) 
        if (BTN_UPDATE == 1) {
            UART_Write_Text("\r\n=== FETCHING NEW LOGS ===\r\n");
            LCD_Cmd(0x01); LCD_Str("PAUSED: UPDATE");
            LCD_Cmd(0xC0); LCD_Str("Checking...");

            // If Bookmark matches Head, we are up to date
            if (bookmark_ptr == eeprom_ptr) {
                 UART_Write_Text("(No new logs)\r\n");
            } else {
                // Loop until Bookmark catches up to Head
                while(bookmark_ptr != eeprom_ptr) {
                    unsigned char t = EEPROM_Read(bookmark_ptr);
                    unsigned char h = EEPROM_Read(bookmark_ptr+1);
                    unsigned char l = EEPROM_Read(bookmark_ptr+2);

                    if(t != 0xFF) {
                        sprintf(buffer, "NEW: T=%dC | H=%d%% | L=%d%%\r\n", t, h, l);
                        UART_Write_Text(buffer);
                        __delay_ms(20);
                    }
                    bookmark_ptr += 3; // Move to next log
                    if(bookmark_ptr >= 45) bookmark_ptr = 0; // Handle Wrap
                }
            }
            UART_Write_Text("=== DONE ===\r\n");

            // Debounce / Wait for Release
            while(BTN_UPDATE == 1) { LED2 = !LED2; __delay_ms(200); }
            LCD_Cmd(0x01);
        }

       
        //BUTTON 2: SHOW LAST 10 LOGS (Fixed)
        if (BTN_LAST10 == 1) {
            UART_Write_Text("\r\n=== LAST 10 LOGS ===\r\n");
            LCD_Cmd(0x01); LCD_Str("PAUSED: LAST 10");

            // Calculate how many logs exist
            int total_logs = (buffer_full) ? 15 : (eeprom_ptr / 3);

            if (total_logs == 0) {
                 UART_Write_Text("(History Empty)\r\n");
            } else {
                // Determine start point (Current - 10)
                int logs_to_show = (total_logs > 10) ? 10 : total_logs;
                int start_index = eeprom_ptr - (logs_to_show * 3);
                if (start_index < 0) start_index += 45; // Handle negative wrap

                sprintf(lcd_buff, "Showing: %d", logs_to_show); LCD_Cmd(0xC0); LCD_Str(lcd_buff);

                // Print the list
                for(int k=0; k < logs_to_show; k++) {
                    unsigned char t = EEPROM_Read(start_index);
                    unsigned char h = EEPROM_Read(start_index+1);
                    unsigned char l = EEPROM_Read(start_index+2);

                    sprintf(buffer, "HIST: T=%dC | H=%d%% | L=%d%%\r\n", t, h, l);
                    UART_Write_Text(buffer);
                    __delay_ms(20);

                    start_index += 3;
                    if(start_index >= 45) start_index = 0;
                }
            }
            UART_Write_Text("=== END LIST ===\r\n");
            while(BTN_LAST10 == 1) { LED1 = !LED1; __delay_ms(200); }
            LCD_Cmd(0x01);
        }


        // SENSOR ACQUISITION
        
        // 1. Read DHT11 (Humidity)
        DHT11_DIR = 0; DHT11_PIN = 0; __delay_ms(25); // Start Signal
        DHT11_PIN = 1; __delay_us(30); DHT11_DIR = 1; // Release Line
        if(DHT11_CheckResponse()) {
            hum = DHT11_ReadByte(); // Humidity
            DHT11_ReadByte(); // Decimals (Ignored)
            DHT11_ReadByte(); // Temp (Ignored - Using LM35)
            DHT11_ReadByte();
            DHT11_ReadByte(); 
        } else hum = 0;

        // 2. Read LM35 (Temperature) - Average 20 samples
        temp_sum = 0;
        for (int i=0; i<20; i++) {
            temp_sum += ADC_Read(LM35_PIN);
            __delay_ms(2);
        }
        temp_adc = temp_sum / 20;
        temp_c = (temp_adc * 489) / 1000; // Convert ADC to Celsius

        // 3. Read RTC (Time)
        I2C_Start(); I2C_Write(0xD0); I2C_Write(0x00); // Set Pointer
        I2C_RepeatedStart(); I2C_Write(0xD1); // Request Read
        sec = BCDtoDecimal(I2C_Read(1));
        min = BCDtoDecimal(I2C_Read(1));
        hour = BCDtoDecimal(I2C_Read(0));
        I2C_Stop();

        // 4. Read LDR (Light)
        ldr_raw = ADC_Read(LDR_PIN);
        light_pct = ((unsigned long)ldr_raw * 100) / 1023; // Convert to %

    
        // === LOGIC & AUTOMATION ===

        // Data Logging: Save if Temp OR Hum changed
        if((temp_c != prev_temp) || (hum != prev_hum)) {
            EEPROM_Write(eeprom_ptr, temp_c);
            EEPROM_Write(eeprom_ptr+1, hum);
            EEPROM_Write(eeprom_ptr+2, light_pct);

            eeprom_ptr += 3;
            if(eeprom_ptr >= 45) {
                eeprom_ptr = 0;
                buffer_full = 1; // Mark buffer as looped
            }

            UART_Write_Text("[SAVE] New Log Added.\r\n");
            prev_temp = temp_c;
            prev_hum = hum;
        }

        // Output Control: Lamp
        if (light_pct < 30) LAMP = 1; else LAMP = 0;

        // Output Control: Fan & Warning
        if (temp_c > 28) {
            FAN = 1;
            LCD_Cmd(0x80); LCD_Str("!! WARNING !!   ");
            LCD_Cmd(0xC0); sprintf(lcd_buff, "FAN ON / HIGH T "); LCD_Str(lcd_buff);
            // Visual Alarm
            for(int k=0; k<5; k++) { LED1 = !LED1; LED2 = !LED2; __delay_ms(100); }
            LED1 = 0; LED2 = 0;
        } else {
            FAN = 0;
            // Normal Display
            LCD_Cmd(0x80); sprintf(lcd_buff, "%02d:%02d T:%dC   ", hour, min, temp_c); LCD_Str(lcd_buff);
            LCD_Cmd(0xC0); sprintf(lcd_buff, "H:%d%% L:%d%%    ", hum, light_pct); LCD_Str(lcd_buff);
            // Heartbeat
            LED1 = 1; LED2 = 0; __delay_ms(100);
            LED1 = 0; __delay_ms(900);
        }

        // Send Live Data to PC
        sprintf(buffer, "TIME: %02d:%02d:%02d | TEMP: %dC | HUM: %d%% | LIGHT: %d%% | STATUS: %s\r\n",
                hour, min, sec, temp_c, hum, light_pct, (temp_c > 28) ? "WARNING" : "NORMAL");
        UART_Write_Text(buffer);
    }
}
