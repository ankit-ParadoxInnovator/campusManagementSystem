#define Reading A0
void setup() {
  // put your setup code here, to run once:
  Serial.begin(9600);
  pinMode(Reading,INPUT);
  

}

void loop() {
  Serial.print("Sensor Reading : ");
  Serial.println(analogRead(Reading));
  delay(500);
  
  // put your main code here, to run repeatedly:

}
