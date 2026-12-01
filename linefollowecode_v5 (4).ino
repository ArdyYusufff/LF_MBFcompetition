#include "U8glib.h"

//Menginstall library U8glib
U8GLIB_SSD1306_128X64 u8g(U8G_I2C_OPT_NONE|U8G_I2C_OPT_DEV_0);  


//----------------------------------------Menentukan pin untuk Button
#define Button_1 5
#define Button_2 6
#define Button_3 7

//----------------------------------------Variable for line sensors with multiplexer 4051
int Sensor_ADC_0[8];
bool bit_Sensor[8];
byte bin_Sensor = 0b00000000;

//----------------------------------------Variabel referensi sensor garis untuk menentukan garis atau warna putih dan hitam
int HighRef[8];
int LowRef[8];
int ResultRef[8];


//----------------------------------------Menentukan PIN untuk 4051 multiplexer
const int selectPins[3] = {2, 3, 4}; 
const int zInput = A0; 

//----------------------------------------Variable untuk menu atau mode
bool calibration_mode = false;
bool sensor_check_mode = false;
bool start_mode = false;


int calibration_process = 1; //-->Variabel untuk urutan proses kalibrasi

//----------------------------------------PIN untuk driver motor L298N
int Motor_L = 11; // in4
int Motor_L_PWM = 10; // in3

int Motor_R_PWM = 9; // in2
int Motor_R = 8; // in1


int PWM_Speed = 150; 

int Kp = 15;
int Ki = 0;
int Kd = 145;


int error, last_error;


#define KONDISI_NONE 0
#define KONDISI_ALL_WHITE 1
#define KONDISI_ALL_BLACK 2
#define KONDISI_T 3
#define KONDISI_L_KANAN 4
#define KONDISI_L_KIRI 5

int input_kondisi = KONDISI_NONE;

void setup() {

  Serial.begin(115200);
  
  //----------------------------------------Mengatur select pin menjadi OUTPUT
  for (int i=0; i<3; i++)
  {
    pinMode(selectPins[i], OUTPUT);
    digitalWrite(selectPins[i], HIGH);
  }
  //----------------------------------------

  //----------------------------------------Buttons PIN menjadi INPUT
  pinMode(Button_1, INPUT_PULLUP);
  pinMode(Button_2, INPUT_PULLUP);
  pinMode(Button_3, INPUT_PULLUP);
  //----------------------------------------

  //----------------------------------------Motor PIN menjadi OUTPUT
  pinMode(Motor_L, OUTPUT);
  pinMode(Motor_R, OUTPUT);
  //----------------------------------------

  u8g.setFont(u8g_font_unifont); //--> Mengatur font pada OLED

  //----------------------------------------Tampilan awal pada OLED
  u8g.firstPage();  
  do {
    u8g.drawFrame(0, 0, 128, 64);  
    u8g.setPrintPos(44, 14); 
    u8g.print("jBOT");
    //u8g.setPrintPos(43, 29); 
    //u8g.print("ROBOT");
    u8g.setPrintPos(55, 34); 
    u8g.print("BY");
    u8g.setPrintPos(25, 59); 
    u8g.print("jRTCman1id");
  } while( u8g.nextPage() );
  //----------------------------------------

  set_default_ref();
  show_nilai_ref();
  delay(1000);
}


void loop() {// letakkan kode utama Anda di sini, untuk dijalankan berulang kali:

  //----------------------------------------MENU pada display oled
  if (start_mode == false) {
    u8g.firstPage();
    do {
      u8g.setPrintPos(45, 14); 
      u8g.print("MENU");
      u8g.setPrintPos(0, 29); 
      u8g.print("1. CALIBRATION");
      u8g.setPrintPos(0, 44); 
      u8g.print("2. CHECK SENSOR");
      u8g.setPrintPos(0, 59); 
      u8g.print("3. START");
    } while( u8g.nextPage() ); 
  }

  
  if (button(1) == LOW && start_mode == false) {
    calibration_mode = true;
    while (button(1) == LOW) {
      delay(100);
    }
    calibration(); //--> Buka subrutin kalibrasi
  }
  

  //----------------------------------------Ketentuan untuk memeriksa sensor garis dan menampilkannya pada Layar OLED
  if (button(2) == LOW && start_mode == false) {
    sensor_check_mode = true;
    while (button(2) == LOW) {
      delay(100);
    }

    //........................................
    while (sensor_check_mode == true) {
      check_Sensor(); //--> 

      u8g.firstPage();  
      do {
        u8g.setPrintPos(16, 14); 
        u8g.print("CHECK SENSOR");
        u8g.setPrintPos(33, 29); 
        printBinaryByte(bin_Sensor);
        u8g.setPrintPos(0, 59); 
        u8g.print("1. BACK");
      } while( u8g.nextPage() );
      
      if (button(1) == LOW) {
        sensor_check_mode = false;
        while (button(1) == LOW) {
          delay(100);
        }
      }
      delay(10);
    }
    //........................................
  }
  //----------------------------------------

  //----------------------------------------Kondisi untuk menghentikan dan memulai robot mengikuti garis
  if (button(3) == LOW) {
    start_mode = !start_mode;
    while (button(3) == LOW) {
      delay(100);
    }
    if (start_mode == true) {
      u8g.firstPage();
      do {
        u8g.setPrintPos(40, 29); 
        u8g.print("START");
        u8g.setPrintPos(0, 59); 
        u8g.print("3. STOP");
      } while( u8g.nextPage() ); 
    }
  }
  //----------------------------------------

  //*********************** KONTROLER PID ***********************
  //PID (Proportional Integral Derivative)
  //Sistem kendali PID digunakan untuk mengkoreksi error dari pengukuran variabel input (sensor) agar output sistem sesuai dengan nilai set point untuk menghasilkan error yang sekecil mungkin.
  
  if (start_mode == true) {

//  counter(byte maxPwm, int kondisi, byte aksiPWM_L,byte aksiPWM_R, byte aksiMaxPwm, int aksidelayTime)
    counter(150, KONDISI_ALL_WHITE, 50, -50, 150, 10000);
    counter(150, KONDISI_ALL_WHITE, 0, 0, 0, 0);
    stop_back_to_menu();
  }
  
}



// Subroutines untuk membaca kondisi si tombol
bool button(int btn_num) {
  bool Button_Result;
  if (btn_num == 1) Button_Result = digitalRead(Button_1);
  if (btn_num == 2) Button_Result = digitalRead(Button_2);
  if (btn_num == 3) Button_Result = digitalRead(Button_3);
  return Button_Result;
}


// Subroutines untuk mendapatkan nilai eror, untuk beberapa kondisi
void check_Error() {
  check_Sensor(); //--> Calling the check_Sensor () subroutine

  //----------------------------------------Mengisi nilai dari kesalahan
  if (bin_Sensor == 0b00000001) error = 13;
  if (bin_Sensor == 0b00000011) error = 11;
  if (bin_Sensor == 0b00000010) error = 9;
  if (bin_Sensor == 0b00000110) error = 7;
  if (bin_Sensor == 0b00000100) error = 5;
  if (bin_Sensor == 0b00001100) error = 3;
  if (bin_Sensor == 0b00001000) error = 1;
  if (bin_Sensor == 0b00011000) error = 0;
  if (bin_Sensor == 0b00010000) error = -1;
  if (bin_Sensor == 0b00110000) error = -3;
  if (bin_Sensor == 0b00100000) error = -5;
  if (bin_Sensor == 0b01100000) error = -7;
  if (bin_Sensor == 0b01000000) error = -9;
  if (bin_Sensor == 0b11000000) error = -11;
  if (bin_Sensor == 0b10000000) error = -13;

  input_kondisi = KONDISI_NONE;
  if ( ((bin_Sensor & 0b10000000) || (bin_Sensor & 0b11000000) || (bin_Sensor & 0b01000000)) 
      && ((bin_Sensor & 0b00000001) || (bin_Sensor & 0b00000011) || (bin_Sensor & 0b00000010) ) ) {
    input_kondisi  = KONDISI_T;
  } else if ((bin_Sensor & 0b10000000) || (bin_Sensor & 0b11000000) || (bin_Sensor & 0b01000000)) {
    input_kondisi  = KONDISI_L_KIRI;
  } else if ((bin_Sensor & 0b00000001) || (bin_Sensor & 0b00000011) || (bin_Sensor & 0b00000010)) {
    input_kondisi  = KONDISI_L_KANAN;
  } else if (bin_Sensor == 0b00000000) {
    input_kondisi  = KONDISI_ALL_WHITE;
  } else if (bin_Sensor == 0b11111111) {
    input_kondisi  = KONDISI_ALL_BLACK;
  }
  
}


// Subroutine untuk membuat motor kanan berputar ke arah depan
void right_Forward() {
  digitalWrite(Motor_R, LOW);
}


// Subroutine untuk membuat motor kanan berputar ke arah  belakang
void right_Backward() {
  digitalWrite(Motor_R, HIGH);
}


// Subroutine untuk membuat motor kiri berputar ke arah depan
void left_Forward() {
  digitalWrite(Motor_L, LOW);
}



// Subroutine untuk membuat motor kiri berputar ke arah belakang
void left_Backward() {
  digitalWrite(Motor_L, HIGH);
}

// Subroutines untuk memperoses pada kalibrasi
void calibration() {
  calibration_process = 1;
  
  u8g.firstPage();
  do {
    u8g.setPrintPos(20, 29); 
    u8g.print("CALIBRATION");
    u8g.setPrintPos(0, 59); 
    u8g.print("1. Done");
  } while( u8g.nextPage() );
  
  for (byte i=0; i<=7; i++) {
    HighRef[i] = 0;
    LowRef[i] = 1023;
  }
  
  while (calibration_mode == true) {
    if (button(1) == LOW) {
      calibration_process++;
      while (button(1) == LOW) {
        delay(100);
      }
    }

    
    if (calibration_process == 1) {
      read_Sensor();
      for (byte i=0; i<=7; i++) {
        if (Sensor_ADC_0[i] > HighRef[i]) HighRef[i] = Sensor_ADC_0[i];
        if (Sensor_ADC_0[i] < LowRef[i]) LowRef[i] = Sensor_ADC_0[i];
      } 
    }
    
    if (calibration_process == 2) {
      for (byte i=0; i<=7; i++) {
        ResultRef[i] = HighRef[i] + LowRef[i];
        ResultRef[i] = ResultRef[i] / 2;
      }
      
      u8g.firstPage();
      do {
        u8g.setPrintPos(20, 29); 
        u8g.print("CALIBRATION");
        u8g.setPrintPos(20, 44); 
        u8g.print("IS COMPLETE");
      } while( u8g.nextPage() );
        
      delay(1000);
      
      calibration_process = 3;
    }
    
    if (calibration_process == 3) {
      check_Sensor();
      u8g.firstPage();  
      do {
        u8g.setPrintPos(16, 14); 
        u8g.print("CHECK SENSOR");
        u8g.setPrintPos(33, 29); 
        printBinaryByte(bin_Sensor);
        u8g.setPrintPos(0, 59); 
        u8g.print("1. BACK");
      } while( u8g.nextPage() );
      delay(10);
    }
    
    if (calibration_process == 4) {
      calibration_mode == false;
      show_nilai_ref();
      return;
    }
  }

  show_nilai_ref();
}

void show_nilai_ref(void){
   // debug hasil kalibrasi
  for (byte i=0; i<=7; i++) {
    
    Serial.print(i);
    Serial.print("-");
    Serial.print(HighRef[i]);
    Serial.print("-");
    Serial.print(LowRef[i]);
    Serial.print("-");
    Serial.println(ResultRef[i]);
    
  }

//  0-882-563-722
//  1-847-299-573
//  2-825-105-465
//  3-872-189-530
//  4-844-97-470
//  5-838-107-472
//  6-853-161-507
//  7-885-558-721
}

void set_default_ref(void) {
  ResultRef[0]=722;
  ResultRef[1]=573;
  ResultRef[2]=465;
  ResultRef[3]=530;
  ResultRef[4]=470;
  ResultRef[5]=472;
  ResultRef[6]=505;
  ResultRef[7]=721;
}

// Subroutines untuk memeriksa sensor berdasarkan hasil nilai dari kalibrasi 
void check_Sensor() {
  read_Sensor(); //--> 

  for (byte i=0; i<=7; i++) {
    if (Sensor_ADC_0[i] > ResultRef[i]) {
      bit_Sensor[i] = HIGH;
    } else {
      bit_Sensor[i] = LOW;
    }
  }
  
  for (byte i=0; i<=7; i++) {
    bitWrite(bin_Sensor, i, bit_Sensor[7-i]);
  }
}

// Subroutines untuk membaca nilai sensor dalam bentuk nilai ADC
void read_Sensor() {
  for (byte pin=0; pin<=7; pin++) {
    selectMultiplexerPin(pin); //--> Select one at a time
    Sensor_ADC_0[pin] = analogRead(A0); //--> and read Z
  }
}

// Subroutines untuk menentukan pin mana yang dibaca dari multiplekser 4051
void selectMultiplexerPin(byte pin) {
  for (int i=0; i<3; i++) {
    if (pin & (1<<i))
      digitalWrite(selectPins[i], HIGH);
    else
      digitalWrite(selectPins[i], LOW);
  }
}

// Subroutine untuk menampilkan hasil sensor dalam bentuk bilangan biner pada Layar OLED
void printBinaryByte(byte value)  {
  for (byte mask = 0x80; mask; mask >>= 1)  {
    u8g.print((mask & value) ? '1' : '0');
  }
}

// aksi
// lost
// kiri
// kanan
void aksi_tanpa_baca_sensor(byte PWM_L,byte PWM_R, byte maxPwm, int delayTime) {
    unsigned time_now = millis();
    byte PWM_L_Val = PWM_L;
    byte PWM_R_Val = PWM_R;
    
    if (PWM_R >= 0) {
      digitalWrite(Motor_R, LOW);
      PWM_R_Val = PWM_R;
    } else {
      digitalWrite(Motor_R, HIGH);
      PWM_R_Val = 255 + PWM_R;
    }

    if (PWM_L >= 0) {
      digitalWrite(Motor_L, LOW);
      PWM_L_Val = PWM_L;
    } else {
      digitalWrite(Motor_L, HIGH);
      PWM_L_Val = 255 + PWM_L;
    }

//    if (PWM_R < 0) PWM_R = 0 - PWM_R;
//    if (PWM_L < 0) PWM_L = 0 - PWM_L;
//    if (PWM_R > 255) PWM_R = 255;
//    if (PWM_L > 255) PWM_L = 255;
//
//    if (digitalRead(Motor_R) == LOW) {
//      PWM_R = abs(PWM_R);
//    } else {
//      PWM_R = 255 - PWM_R;
//    }
//
//    if (digitalRead(Motor_L) == LOW) {
//      PWM_L = abs(PWM_L);
//    } else {
//      PWM_L = 255 - PWM_L;
//    }

//    while(millis() < time_now + delayTime){
      analogWrite(Motor_R_PWM, PWM_R_Val);
      analogWrite(Motor_L_PWM, PWM_L_Val);
//    } 
    delay(delayTime);
}

void counter(byte maxPidPwm, int kondisi, byte aksiPWM_L,byte aksiPWM_R, byte aksiMaxPwm, int aksidelayTime){
  int PWM_Max_R = maxPidPwm;
  int PWM_Max_L = maxPidPwm;
  
  while(1){
      
    check_Error(); //--> Panggil subrutin check_Error() untuk mendapatkan nilai Error.

    Serial.print("error: ");
    Serial.println(error);
    Serial.print("kondisi: ");
    Serial.println(input_kondisi);
    
    if (input_kondisi == kondisi) {
      aksi_tanpa_baca_sensor(aksiPWM_L, aksiPWM_R, aksiMaxPwm, aksidelayTime);
      return;
    }

    //........................................Perhitungan PID
    int P = error;
    int I = I + error;
    int D = error - last_error;
    int PID = (Kp * P) + (Ki * I) + (Kd * D); 
    //........................................

    //........................................Menerapkan hasil perhitungan PID ke motor driver.
    int PWM_R = PWM_Max_R - PID;
    int PWM_L = PWM_Max_L + PID;
    PWM_R = PWM_R - PID;
    PWM_L = PWM_L + PID; 

    last_error = error;

    if (PWM_R >= 0) {
      right_Forward();
    } else {
      right_Backward();
    }

    if (PWM_L >= 0) {
      left_Forward();
    } else {
      left_Backward();
    }

    if (PWM_R < 0) PWM_R = 0 - PWM_R;
    if (PWM_L < 0) PWM_L = 0 - PWM_L;
    if (PWM_R > 255) PWM_R = 255;
    if (PWM_L > 255) PWM_L = 255;

    if (digitalRead(Motor_R) == LOW) {
      PWM_R = abs(PWM_R); 
    } else {
      PWM_R = 255 - PWM_R;
    }

    if (digitalRead(Motor_L) == LOW) {
      PWM_L = abs(PWM_L);
    } else {
      PWM_L = 255 - PWM_L;
    }

    analogWrite(Motor_R_PWM, PWM_R);
    analogWrite(Motor_L_PWM, PWM_L); 
  }
}

void stop_back_to_menu(){
  start_mode = false;
}
