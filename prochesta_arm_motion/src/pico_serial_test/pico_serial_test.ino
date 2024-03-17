bool serial_received;
#define MSG_LEN 45


char sending_data_buffer[MSG_LEN];
char receiving_data_buffer[MSG_LEN];
int bytes_read;
double cmd_positions[6];

void send_data(double *state_positions) {
  String s = String(state_positions[0]);
  for (int i = 1; i < 6; i++) {
    s += String("_") + state_positions[i];
  }
  for (int i = 0, j = s.length(); i < MSG_LEN; i++) {
    if (i < j) {
      sending_data_buffer[i] = s.c_str()[i];
    } else {
      sending_data_buffer[i] = '_';
    }
  }
  Serial.flush();
  Serial.println(sending_data_buffer);
}

void read_data() {
  bytes_read = Serial.readBytes(receiving_data_buffer, MSG_LEN);
  // Serial.print("receiving_data:");
  // Serial.println(receiving_data_buffer);
  if (bytes_read > 0) {
    // Serial.println(bytes_read);
    for (int i = 0, j = 0, last_i = 0; i < bytes_read && j < 6; i++) {
      if (receiving_data_buffer[i] == '_' || receiving_data_buffer[i] == '\r' || receiving_data_buffer[i] == '\n') {
        sscanf(receiving_data_buffer + last_i, "%lf", &cmd_positions[j++]);
        // Serial.print("receiving_data_buffer + last_i:");
        // Serial.print(receiving_data_buffer + last_i);
        // Serial.print("J:");
        // Serial.println(j);
        last_i = i + 1;
      }
    }
    // for (int i = 0; i < 6; i++) {
    //   Serial.print(i);
    //   Serial.print(":");
    //   Serial.println(cmd_positions[i]);
    // }
  }
}
int count;

void setup() {
  Serial.setTimeout(100);
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  serial_received = false;
  count = 70;
}
void loop() {
  if (Serial.available() > 0) {
    read_data();
    send_data(cmd_positions);
  }
  double positions[6];
  positions[0] = 90;
  positions[1] = 80;
  positions[2] = 0;
  positions[3] = 5;
  positions[4] = 360;
  positions[5] = 40.3333;
  if (count-- > 0) {
    send_data(positions);
  }
  delay(100);
}