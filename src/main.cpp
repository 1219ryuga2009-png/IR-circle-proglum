#include <Arduino.h>
#include <math.h> // 逆三角関数用



#define Start 0xAA
#define End 0xFF
#define outputpin 6
//========================
// EMAフィルター
//========================
/* const float EMA_ALPHA = 0.3;      // 0.1～0.5くらいで調整
float emaValue[16] = {0};
bool emaInitialized = false; */
float deg = 0;

// センサーのピン番号
const int sensorPins[16] = {0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 13, 14, 15, 16, 17, 18};
const float sensorCrct[16] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0 , 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};

// 各センサーが配置されている物理的な角度（ラジアン）
const float sensorAngles[16] = { 
  180.0 * PI / 180.0,
  157.5 * PI / 180.0, 
  135.0 * PI / 180.0,
  112.5 * PI / 180.0,
  90.0 * PI / 180.0,
  67.5 * PI / 180.0,
  45.0 * PI / 180.0,
  22.5 * PI / 180.0,
  0.0 * PI / 180.0,
  337.5 * PI / 180.0,
  315.0 * PI / 180.0,
  292.5 * PI / 180.0,
  270.0 * PI / 180.0,
  247.5 * PI / 180.0,
  225.0 * PI / 180.0,
   //index8 
/*   202.5 * PI / 180.0,   // index 9
  225.0 * PI / 180.0,   // index 10
  247.5 * PI / 180.0,   // index 11
  270.0 * PI / 180.0,   // index 12
  292.5 * PI / 180.0,   // index 13
  315.0 * PI / 180.0,   // index 14
  337.5 * PI / 180.0,   // index 15
  0.0 * PI / 180.0,   // index 0
  22.5 * PI / 180.0,   // index 1
  45.0 * PI / 180.0,   // index 2
  67.5 * PI / 180.0,   // index 3
  90.0 * PI / 180.0,     // index 4
  112.5 * PI / 180.0,    // index 5
  135.0 * PI / 180.0,    // index 6
  157.5 * PI / 180.0 */   // index 7
};

void sendint16_t(uint16_t v3 )
{
  uint8_t v2 = (v3 >> 8) & 0xFF;
  uint8_t v1 = 0xFF & v3;
  if (v1 == Start || v1 == End)
  {
    v1--;
  }
  
  Serial1.write(v1);
  Serial1.write(v2);
}



void setup() {
  Serial.begin(115200);
  Serial1.begin(115200);
  //Serial.println("START");
  analogWriteResolution(10);
  analogReadResolution(10);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
/*   for (int i = 0; i < 16; i++) {
    pinMode(sensorPins[i], INPUT);
    emaValue[i] = 0; 
  }*/
}

void loop()
{
  float weights[16];
  float strengthSum = 0;
  
  int maxIndex = 0;
  float maxWeight = -1.0;

  // 1. 全センサーの値を読み込み、重みを計算。同時に最大値のインデックスを探す
  for (int i = 0; i < 16; i++) {
  int rawValue = analogRead(sensorPins[i]);
  
  // 初回だけ現在値で初期化
/*   if(!emaInitialized){
    emaValue[i] = rawValue;
    } */
  
// EMAフィルター
/*   emaValue[i] = EMA_ALPHA * rawValue
            + (1.0 - EMA_ALPHA) * emaValue[i]; */ 

// フィルター後の値を使用
  float weight = 1023.0 - rawValue; //emaValue[i]
  

    
    if(weight < 0) weight = 0;
    weights[i] = weight;
    strengthSum += weight; // strengthSumは判定用に全合計のままにする、または3つ分にするかは全体の敷居値(300)の設定次第です。ここでは全体合計として残しています。
  



    // 最大値を持つセンサー（中心）を特定
    if (weight > maxWeight) {
      maxWeight = weight;
      maxIndex = i;
    }
  }
 // emaInitialized = true;
  Serial.println(strengthSum);
  Serial.print("  ");
  
  int write_value = 0; // デフォルト（無反応時）

  // 一定以上の反応がある場合のみ計算
  Serial1.write(Start);

  if (strengthSum > 70) 
  { 
/*     if(strengthSum > 3100) {
      digitalWrite(resetpin, LOW);
    } else {
      digitalWrite(resetpin, HIGH);
    }  */

    // 2. 最大値のセンサーとその左右のセンサーのインデックスを決定（円状にループさせる）
  int targetIndices[5] = {
    (maxIndex - 2 + 16) % 16,
    (maxIndex - 1 + 16) % 16,
    maxIndex,
    (maxIndex + 1) % 16,
    (maxIndex + 2) % 16
  };



    // 3. 選ばれた5つのセンサーのみでベクトル合成
    float totalX = 0;
    float totalY = 0;

  for(int k=0;k<5;k++){
    int idx = targetIndices[k];
    totalX += sensorCrct[idx] * weights[idx] * cos(sensorAngles[idx]);
    totalY += sensorCrct[idx] * weights[idx] * sin(sensorAngles[idx]);
  }

    // 4. 本来の角度（ラジアン: -PI to PI）を求める
    float realAngle = atan2(totalY, totalX); 

    // 5. 正面(0度)を基準に 0 〜 2PI の範囲に変換
    float adjustedAngle = realAngle;
    if (adjustedAngle < 0) {
      adjustedAngle += 2.0 * PI;
    }

    // 6. アナログ出力用に 0-1023 にスケーリング
    write_value = (int)(adjustedAngle / (2.0 * PI) * 1023.0);
   // Serial.print(write_value);
    Serial.print("  "); 
    
    
    // シリアル表示用
     deg = adjustedAngle * 180.0 / PI;
    //Serial.print("Real Degree: ");
    Serial.println(deg); 
    sendint16_t(deg);
    Serial1.write( uint8_t(uint8_t(strengthSum) & 0xFF) );
  }
  else
  
    {
/*     write_value = 1023;
    Serial.println(write_value);  */
    sendint16_t(0b1111111111);
    Serial1.write(0b11110000);
    }
  Serial1.write(End);
  
 // analogWrite(outputpin, write_value);
} 