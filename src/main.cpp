#include <Arduino.h>
#include <ESP32Servo.h>

Servo servoX;
Servo servoY;

const int pinX = 1;
const int pinY = 2;

// ==========================================
// 串口 1：专门负责【接收】云台追踪数据
// ==========================================
const int RX1_PIN = 20; 
const int TX1_PIN = 19; 

// ==========================================
// 串口 2：专门负责【发送】触发字符 'c'
// ==========================================
const int RX2_PIN = 10; 
const int TX2_PIN = 9; 

// ==========================================
// 外部触发引脚配置
// ==========================================
const int DETECT_PIN = 4;      
bool lastPinState = LOW;       

// ==========================================
// 云台控制核心参数
// ==========================================
float currentAngleX = 90.0;
float currentAngleY = 90.0;
float Kp = 0.02;  
float Kd = 0.1;  
const float ALPHA = 0.4; 
const int DEADZONE = 5; 

// ==========================================
// 滤波算法变量
// ==========================================
const int FILTER_SIZE = 5;     
int xHistory[FILTER_SIZE] = {0}; 
int yHistory[FILTER_SIZE] = {0}; 
int historyIndex = 0;            

float ema_1_x = 0, ema_2_x = 0;
float ema_1_y = 0, ema_2_y = 0;
float last_error_x = 0;
float last_error_y = 0;
bool firstRun = true; 

// 取中值函数
int getMedian(int* array, int size) {
    int sorted[size];
    for (int i = 0; i < size; i++) sorted[i] = array[i];
    for (int i = 1; i < size; i++) {
        int key = sorted[i];
        int j = i - 1;
        while (j >= 0 && sorted[j] > key) {
            sorted[j + 1] = sorted[j];
            j = j - 1;
        }
        sorted[j + 1] = key;
    }
    return sorted[size / 2];
}

void setup() {
    // 1. 初始化电脑调试串口
    Serial.begin(115200);          
    
    // 2. 初始化硬件串口 1 和 2
    Serial1.begin(115200, SERIAL_8N1, RX1_PIN, TX1_PIN); 
    Serial2.begin(115200, SERIAL_8N1, RX2_PIN, TX2_PIN); 
    
    // 3. 配置引脚 4 为内部下拉输入模式，防止引脚悬空产生误报
    pinMode(DETECT_PIN, INPUT_PULLDOWN);

    // 4. 初始化舵机
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    servoX.setPeriodHertz(50);
    servoY.setPeriodHertz(50);
    servoX.attach(pinX, 500, 2400);
    servoY.attach(pinY, 500, 2400);

    servoX.write(currentAngleX);
    servoY.write(currentAngleY);

    Serial.println("\n=== 系统已启动 ===");
    Serial.println("[就绪] 串口1 (RX=20) 监听视觉追踪数据...");
    Serial.println("[就绪] 串口2 (TX=21) 等待引脚4触发发送...");
}

void loop() {
    // ==========================================
    // 任务 A：无阻塞边缘检测 -> 串口 2 发送
    // ==========================================
    // 读取引脚状态只需几微秒，完全不影响云台追踪
    bool currentPinState = digitalRead(DETECT_PIN);
    
    if (currentPinState == HIGH && lastPinState == LOW) {
        Serial2.print('c'); // 硬件级写入 FIFO 发送，极快且不阻塞
        Serial.println("-> 引脚4高电平，串口2 已发送字符: c"); 
        delay(5); // 轻微软件去抖，5ms 足够且不会让云台产生肉眼可见的卡顿
    }
    lastPinState = currentPinState; 

    // ==========================================
    // 任务 B：串口 1 监听 -> 云台双轴追踪
    // ==========================================
    if (Serial1.available() > 0) {
        char startChar = Serial1.read(); 
        
        if (startChar == '<') {
            int raw_dx = Serial1.parseInt(); 
            int raw_dy = Serial1.parseInt();

            if (raw_dx == 0 && raw_dy == 0) {
                // 目标丢失，平滑回中
                currentAngleX += (90.0 - currentAngleX) * 0.05;
                currentAngleY += (90.0 - currentAngleY) * 0.05;
                firstRun = true; 
            } 
            else {
                // 1. 数据更新与中值滤波
                xHistory[historyIndex] = raw_dx;
                yHistory[historyIndex] = raw_dy;
                historyIndex = (historyIndex + 1) % FILTER_SIZE;

                int median_dx = getMedian(xHistory, FILTER_SIZE);
                int median_dy = getMedian(yHistory, FILTER_SIZE);

                // 2. 死区控制 (防抖关键)
                if (abs(median_dx) < DEADZONE) median_dx = 0;
                if (abs(median_dy) < DEADZONE) median_dy = 0;

                // 3. 二阶 EMA 低通滤波
                if (firstRun) {
                    ema_1_x = ema_2_x = median_dx;
                    ema_1_y = ema_2_y = median_dy;
                    last_error_x = median_dx;
                    last_error_y = median_dy;
                    firstRun = false;
                } else {
                    ema_1_x = ALPHA * median_dx + (1 - ALPHA) * ema_1_x;
                    ema_2_x = ALPHA * ema_1_x   + (1 - ALPHA) * ema_2_x;
                    
                    ema_1_y = ALPHA * median_dy + (1 - ALPHA) * ema_1_y;
                    ema_2_y = ALPHA * ema_1_y   + (1 - ALPHA) * ema_2_y;
                }

                // 4. PD 控制器计算
                float derivative_x = ema_2_x - last_error_x;
                float derivative_y = ema_2_y - last_error_y;

                float output_x = (ema_2_x * Kp) + (derivative_x * Kd);
                float output_y = (ema_2_y * Kp) + (derivative_y * Kd);

                currentAngleX -= output_x;
                currentAngleY += output_y; 

                last_error_x = ema_2_x;
                last_error_y = ema_2_y;
            }

            // 5. 硬件物理限位安全保护
            currentAngleX = constrain(currentAngleX, 10.0, 170.0);
            currentAngleY = constrain(currentAngleY, 60.0, 135.0); 

            // 6. 执行动作
            servoX.write(currentAngleX);
            servoY.write(currentAngleY);
        }
        
        // 清理串口1的残留冗余字符（如换行符或损坏的半截数据），保证下一帧的实时性
        while (Serial1.available() > 0) Serial1.read(); 
    }
}