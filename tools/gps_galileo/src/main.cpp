// ATGM336H -> enable Galileo, then bridge USB serial <-> GPS so you can watch
// the output and send more commands by hand.
//
// Wiring (swap the two defines if your TX/RX are the other way round):
//   Pico GP6 (TX) -> module RXD
//   Pico GP7 (RX) <- module TXD
//   3V3 / GND shared
//
// Uses SerialPIO, so any pins work (GP6/GP7 are not hardware-UART TX/RX on
// the standard pin mux).
//
// IMPORTANT: Galileo needs a newer module. ATGM336H-5N (AT6558 chip) only does
// GPS/BDS/GLONASS and ignores the Galileo bit. ATGM336H-6N (AT6668) has
// Galileo. The $PCAS06 replies printed at boot tell you which one you have.
//
// USB console commands (type a line, Enter):
//   $PCAS...          sent as-is; checksum added if you leave off "*XX"
//   mode <n>          send $PCAS04,<n> (GNSS bitmask, see below)
//   save              send $PCAS00 (store config in module flash)
//   stats             print sentence counts per constellation
//   quiet / loud      hide / show the raw NMEA stream

#include <Arduino.h>
#include <SerialPIO.h>

#define GPS_TX_PIN 6 // Pico -> module RXD
#define GPS_RX_PIN 7 // Pico <- module TXD
#define GPS_BAUD 9600

// PCAS04 GNSS mask: bit0 GPS, bit1 BDS, bit2 GLONASS, bit3 Galileo.
// 15 = GPS+BDS+GLONASS+Galileo. Try 9 (GPS+Galileo) if 15 is rejected.
#define GNSS_MASK 15
// Write the config to the module's flash so it survives power cycles.
#define SAVE_TO_FLASH 1

SerialPIO gps(GPS_TX_PIN, GPS_RX_PIN);

static bool g_echo = true;
static uint32_t g_cnt[6]; // GP, GB/BD, GL, GA, GN, other
static const char *kNames[6] = {"GPS(GP)", "BDS(GB/BD)", "GLONASS(GL)",
                                "Galileo(GA)", "multi(GN)", "other"};

static void sendNmea(const String &body) {
  // body = text between '$' and '*'
  uint8_t cs = 0;
  for (size_t i = 0; i < body.length(); i++) cs ^= (uint8_t)body[i];
  char tail[8];
  snprintf(tail, sizeof tail, "*%02X\r\n", cs);
  String line = "$" + body + tail;
  gps.print(line);
  Serial.print(">> ");
  Serial.print(line);
}

static void sendRaw(String s) {
  s.trim();
  if (s.startsWith("$")) s.remove(0, 1);
  int star = s.indexOf('*');
  if (star >= 0) s = s.substring(0, star); // recompute checksum anyway
  sendNmea(s);
}

static void countSentence(const String &line) {
  if (line.length() < 6 || line[0] != '$') return;
  String t = line.substring(1, 3);
  int idx = 5;
  if (t == "GP") idx = 0;
  else if (t == "GB" || t == "BD") idx = 1;
  else if (t == "GL") idx = 2;
  else if (t == "GA") idx = 3;
  else if (t == "GN") idx = 4;
  g_cnt[idx]++;
}

static void printStats() {
  Serial.println("--- sentence counts ---");
  for (int i = 0; i < 6; i++) Serial.printf("  %-12s %lu\n", kNames[i], (unsigned long)g_cnt[i]);
  Serial.println(g_cnt[3] ? "  Galileo sentences seen: YES"
                          : "  Galileo sentences seen: none yet (needs sky view; or module has no Galileo)");
}

// Forward GPS bytes to USB for `ms` milliseconds, line-buffered for counting.
static String g_gpsLine;
static void pumpGps() {
  while (gps.available()) {
    char c = (char)gps.read();
    if (g_echo) Serial.write(c);
    if (c == '\n') {
      g_gpsLine.trim();
      countSentence(g_gpsLine);
      g_gpsLine = "";
    } else if (g_gpsLine.length() < 120) {
      g_gpsLine += c;
    }
  }
}
static void pumpFor(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) pumpGps();
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 4000) {}
  gps.begin(GPS_BAUD);

  Serial.println("\n=== ATGM336H Galileo setup ===");
  pumpFor(1500); // confirm the module is talking

  Serial.println("--- module info ---");
  sendNmea("PCAS06,0"); // firmware version
  pumpFor(500);
  sendNmea("PCAS06,1"); // hardware model / serial
  pumpFor(500);
  sendNmea("PCAS06,2"); // current multi-GNSS work mode
  pumpFor(500);

  Serial.printf("--- setting GNSS mask %d ---\n", GNSS_MASK);
  sendNmea(String("PCAS04,") + GNSS_MASK);
  pumpFor(1000);
#if SAVE_TO_FLASH
  sendNmea("PCAS00");
  pumpFor(500);
#endif
  sendNmea("PCAS06,2"); // read the mode back
  pumpFor(1000);

  Serial.println("--- done; streaming. Type 'stats' after a few minutes outdoors ---");
}

void loop() {
  pumpGps();

  static String cmd;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c != '\n') { cmd += c; continue; }
    cmd.trim();
    if (cmd.startsWith("$")) sendRaw(cmd);
    else if (cmd.startsWith("mode ")) sendNmea("PCAS04," + cmd.substring(5));
    else if (cmd == "save") sendNmea("PCAS00");
    else if (cmd == "stats") printStats();
    else if (cmd == "quiet") g_echo = false;
    else if (cmd == "loud") g_echo = true;
    else if (cmd.length()) Serial.println("?? commands: $PCAS..., mode <n>, save, stats, quiet, loud");
    cmd = "";
  }
}
