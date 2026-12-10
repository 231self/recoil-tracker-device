#ifdef NANO_SERIAL_CHECK_RENODE
auto& console = Serial1;
#else
auto& console = Serial;
#endif

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  console.begin(115200);
  console.println("Nano 33 BLE Sense Rev2 serial check");
}

void loop() {
  static bool ledOn = false;
  ledOn = !ledOn;
  digitalWrite(LED_BUILTIN, ledOn ? HIGH : LOW);
  console.println(ledOn ? "LED on" : "LED off");
  delay(500);
}
