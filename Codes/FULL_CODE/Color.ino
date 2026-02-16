// void read_color(){
//   uint16_t r_raw, g_raw, b_raw, c_raw;
//   tcs.getRawData(&r_raw,&g_raw,&b_raw,&c_raw);
//   float sum = r_raw+g_raw+b_raw; if(sum==0) sum=1;
//   float r=(r_raw/sum)*255, g=(g_raw/sum)*255, b=(b_raw/sum)*255;
//   float lux=tcs.calculateLux(r_raw,g_raw,b_raw);
//   float ct = tcs.calculateColorTemperature_dn40(r_raw,g_raw,b_raw,c_raw);

//   Serial.print("R:");Serial.print(r_raw);Serial.print(" G:");Serial.print(g_raw);Serial.print(" B:");Serial.println(b_raw);
//   Serial.print("Rn:");Serial.print(r);Serial.print(" Gn:");Serial.print(g);Serial.print(" Bn:");Serial.println(b);

//   String detected = detectColor(r,g,b,lux);
//   Serial.print("Detected: "); Serial.println(detected);
//   delay(150);
// }

// String detectColor(float r,float g,float b,float lux){
//   if(r>120 && g<80 && b<80) return "Red";
//   if(g>100 && r<80 && b<100) return "Green";
//   return "Unknown";
// }

int detectBoxColor(){
  Serial.print("detectBoxColor");
  return 4;
}

int detectGroundColor(){
  Serial.print("detectGroundColor");
  return 4;
}

int colorAligned(){
  Serial.print("colorAligned");
  return 4;
}