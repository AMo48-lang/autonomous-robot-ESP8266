#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ArduinoJson.h>

// --- Configuration du serveur web ---
ESP8266WebServer server(80);
const char* ssid = "HUAWEI P20 lite";       
const char* password = "1234567890";

// --- Pins moteurs pour 4 moteurs (2x2 en parallèle) ---
#define MOTOR_LEFT_FORWARD    D1 // GPIO5
#define MOTOR_LEFT_BACKWARD   D2 // GPIO4
#define MOTOR_RIGHT_FORWARD   D3 // GPIO0
#define MOTOR_RIGHT_BACKWARD  D7 // GPIO13 
#define MOTOR_LEFT_PWM        D5 // GPIO14
#define MOTOR_RIGHT_PWM       D6 // GPIO12
#define TRIG_PIN D8
#define ECHO_PIN D4
#define STATUS_LED D0

// --- Variables globales ---
String lastCommand = "stop";
unsigned long lastCommandTime = 0;
int motorSpeed = 70; // Vitesse de base (0-255)
bool motorsEnabled = true;

// --- PARAMÈTRES DE CALIBRATION DU ROBOT ---
const float WHEEL_DIAMETER_CM = 6.5; // Diamètre des roues en cm (ex: 6.5cm)
const float WHEEL_CIRCUMFERENCE_CM = WHEEL_DIAMETER_CM * PI; // Circonférence des roues
// Distance entre les centres des roues gauche et droite (axe des roues)
const float ROBOT_WIDTH_CM = 14.5; // Largeur de l'empattement en cm (ex: 15cm)

// Vitesse du robot en cm/seconde à motorSpeed (70/255)
// Vitesse_cm_s = 100 / temps_mesuré
const float ROBOT_SPEED_CM_PER_SEC = 60.12; 

// Durée en ms pour tourner 1 degré à motorSpeed (pour les rotations sans encodeurs)
// (ou utilisez la formule géométrique: temps = PI * ROBOT_WIDTH_CM * angle_rad / (WHEEL_CIRCUMFERENCE_CM * motor_RPM_equivalent))
const float MS_PER_DEGREE_TURN = 3.7;

// --- Déclarations des fonctions de base du système ---
void initializePinsSecure();
void setupHCSR04();
void emergencyMotorStop();
void verifyMotorStates();
void connectToWiFi();
void reconnectWiFi();
void setupWebServer();
void handleRoot();
void handleCommand();
void handleCommandPost();
void handleStatus();
void handleStop();
void handleTest();
void handleVerify();
void handleNotFound();
bool executeCommand(String command);
void moveForward();
void moveBackward();
void turnLeft(); // Déclaration
void turnRight(); // Déclaration
void stopMotors();
void testMotors();
void checkCommandTimeout();
void updateStatusLED();
void setMotorSpeed(int speed); // Déclaration pour régler la vitesse dynamiquement
void checkObstacleDistance();
void moveDistanceCm(float cm);
void rotateDegrees(float degrees);
bool parseAndExecutePreciseCommand(String command); 

// *** DÉFINITIONS DES FONCTIONS DE CONTRÔLE PRÉCIS (DÉPLACÉES ICI POUR RÉSOLVE L'ERREUR "UNDEFINED REFERENCE") 
void moveDistanceCm(float cm) {
    if (!motorsEnabled) {
        Serial.println("Moteurs désactivés, moveDistanceCm ignorée.");
        return;
    }
    if (cm < 0) {
        Serial.println("Distance négative, utiliser moveBackward si nécessaire.");
        return;
    }
    stopMotors(); delay(50); // Assurer l'arrêt avant de commencer
    // Calcul du temps nécessaire pour parcourir la distance
    // temps (ms) = (distance_cm / vitesse_cm_sec) * 1000
    unsigned long duration_ms = (unsigned long)((cm / ROBOT_SPEED_CM_PER_SEC) * 1000.0);
    Serial.print("Mouvement: Avancer de "); Serial.print(cm); Serial.print(" cm pendant "); Serial.print(duration_ms); Serial.println(" ms");
    moveForward(); // Démarrer les moteurs en avant
    delay(duration_ms); // Attendre la durée calculée
    stopMotors(); // Arrêter les moteurs après la durée
    Serial.println("Fin de moveDistanceCm");
}
void rotateDegrees(float degrees) {
    if (!motorsEnabled) {
        Serial.println("Moteurs désactivés, rotateDegrees ignorée.");
        return;
    }
    stopMotors(); delay(50); // Assurer l'arrêt avant de commencer
    // Calcul du temps nécessaire pour tourner l'angle donné
    // duration_ms = abs(degrees) * MS_PER_DEGREE_TURN
    unsigned long duration_ms = (unsigned long)(fabs(degrees) * MS_PER_DEGREE_TURN);
    if (degrees > 0) { // Rotation à droite
        Serial.print("Rotation: Droite de "); Serial.print(degrees); Serial.print(" degrés pendant "); Serial.print(duration_ms); Serial.println(" ms");
        turnRight(); // Démarrer la rotation droite
    } else if (degrees < 0) { // Rotation à gauche
        Serial.print("Rotation: Gauche de "); Serial.print(fabs(degrees)); Serial.print(" degrés pendant "); Serial.print(duration_ms); Serial.println(" ms");
        turnLeft(); // Démarrer la rotation gauche
    } else {
        Serial.println("Angle de rotation nul, aucune action.");
        return;
    }
    delay(duration_ms); // Attendre la durée calculée
    stopMotors(); // Arrêter les moteurs après la durée
    Serial.println("Fin de rotateDegrees");
}

// ************************************************************************************************************
// *** FIN DES DÉFINITIONS DES FONCTIONS DE CONTRÔLE PRÉCIS ***
// ************************************************************************************************************

void setup() {
    Serial.begin(115200);
    delay(100);
    Serial.println("=== ESP8266 Smart Car - Précision de navigation ===");
    // 🚨 ARRÊT D'URGENCE IMMÉDIAT - PREMIÈRE PRIORITÉ
    initializePinsSecure();
    emergencyMotorStop();
    delay(200);
    emergencyMotorStop(); // Double sécurité
    connectToWiFi();    // Connexion manuelle désormais
    // Serveur web
    setupWebServer();
    server.begin();
    Serial.println("✅ Serveur Web démarré");
    Serial.print("🌐 IP locale : ");
    Serial.println(WiFi.localIP());
    Serial.println("⚡ 4 moteurs contrôlés (2 gauches + 2 droits en parallèle)");
    Serial.println("🔧 MODIFICATION: RIGHT_BACKWARD maintenant sur D7");
    digitalWrite(STATUS_LED, HIGH); // Allume la LED pour indiquer que c'est prêt
    // Vérification finale des états
    verifyMotorStates();
    setupHCSR04();
    Serial.println("=== Système prêt - MOTEURS SÉCURISÉS ===");
    Serial.println("!!! Calibrez ROBOT_SPEED_CM_PER_SEC et MS_PER_DEGREE_TURN pour la précision !!!");
}

void loop() {
    server.handleClient();
    checkCommandTimeout();
    checkObstacleDistance();
    updateStatusLED();
    if (WiFi.status() != WL_CONNECTED) {
        reconnectWiFi();
    }
    delay(10); // Petite pause pour ne pas saturer le CPU
}

// 🚨 INITIALISATION SÉCURISÉE DES PINS - FONCTION CRITIQUE
void initializePinsSecure() {
    Serial.println("🔒 Initialisation sécurisée critique des pins...");
    Serial.println("🔧 RIGHT_BACKWARD sur D7 (plus stable que D4)");
    pinMode(MOTOR_LEFT_FORWARD, OUTPUT);
    pinMode(MOTOR_LEFT_BACKWARD, OUTPUT);
    pinMode(MOTOR_RIGHT_FORWARD, OUTPUT);
    pinMode(MOTOR_RIGHT_BACKWARD, OUTPUT);
    pinMode(MOTOR_LEFT_PWM, OUTPUT);
    pinMode(MOTOR_RIGHT_PWM, OUTPUT);
    pinMode(STATUS_LED, OUTPUT);
    digitalWrite(MOTOR_LEFT_FORWARD, LOW);
    digitalWrite(MOTOR_LEFT_BACKWARD, LOW);
    digitalWrite(MOTOR_RIGHT_FORWARD, LOW);
    digitalWrite(MOTOR_RIGHT_BACKWARD, LOW);
    digitalWrite(STATUS_LED, LOW);
    analogWrite(MOTOR_LEFT_PWM, 0);
    analogWrite(MOTOR_RIGHT_PWM, 0);
    delay(500); // Délai critique pour stabilisation électronique
    Serial.println("✅ Pins initialisés et forcés à l'arrêt");
}

// 🚨 ARRÊT D'URGENCE IMMÉDIAT - Fonction critique pour 4 moteurs
void emergencyMotorStop() {
    Serial.println("🚨 ARRÊT D'URGENCE - 4 moteurs");
    analogWrite(MOTOR_LEFT_PWM, 0);
    analogWrite(MOTOR_RIGHT_PWM, 0);
    delay(50);
    digitalWrite(MOTOR_LEFT_FORWARD, LOW);
    digitalWrite(MOTOR_LEFT_BACKWARD, LOW);
    digitalWrite(MOTOR_RIGHT_FORWARD, LOW);
    digitalWrite(MOTOR_RIGHT_BACKWARD, LOW);
    delay(50);
    analogWrite(MOTOR_LEFT_PWM, 0);
    analogWrite(MOTOR_RIGHT_PWM, 0);
    delay(200);
    Serial.println("🚨 ARRÊT D'URGENCE CONFIRMÉ - 4 moteurs stoppés");
}

// 🔍 VÉRIFICATION DES ÉTATS MOTEURS
void verifyMotorStates() {
    Serial.println("🔍 Vérification finale des états moteurs:");
    Serial.println("  LEFT_FORWARD (D1): " + String(digitalRead(MOTOR_LEFT_FORWARD)) + " (doit être 0)");
    Serial.println("  LEFT_BACKWARD (D2): " + String(digitalRead(MOTOR_LEFT_BACKWARD)) + " (doit être 0)");
    Serial.println("  RIGHT_FORWARD (D3): " + String(digitalRead(MOTOR_RIGHT_FORWARD)) + " (doit être 0)");
    Serial.println("  RIGHT_BACKWARD (D7): " + String(digitalRead(MOTOR_RIGHT_BACKWARD)) + " (doit être 0) [NOUVEAU PIN]");
    bool problem = false;
    if (digitalRead(MOTOR_LEFT_FORWARD) == HIGH) {
        Serial.println("⚠️ PROBLÈME: LEFT_FORWARD à HIGH !");
        problem = true;
    }
    if (digitalRead(MOTOR_LEFT_BACKWARD) == HIGH) {
        Serial.println("⚠️ PROBLÈME: LEFT_BACKWARD à HIGH !");
        problem = true;
    }
    if (digitalRead(MOTOR_RIGHT_FORWARD) == HIGH) {
        Serial.println("⚠️ PROBLÈME: RIGHT_FORWARD à HIGH !");
        problem = true;
    }
    if (digitalRead(MOTOR_RIGHT_BACKWARD) == HIGH) {
        Serial.println("⚠️ PROBLÈME: RIGHT_BACKWARD (D7) à HIGH !");
        problem = true;
    }
    if (problem) {
        Serial.println("🚨 CORRECTION D'URGENCE");
        emergencyMotorStop();
    } else {
        Serial.println("✅ Tous les moteurs sont correctement à l'arrêt");
    }
}

// === Connexion WiFi via WiFiManager ===
void connectToWiFi() {
    Serial.println("🔌 Connexion manuelle au Wi-Fi...");
    WiFi.begin(ssid, password);
    unsigned long startAttemptTime = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startAttemptTime < 15000) {
        delay(500);
        Serial.print(".");
    }
    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\n✅ Connexion Wi-Fi réussie !");
        Serial.print("🌐 IP locale : ");
        Serial.println(WiFi.localIP());
    } else {
        Serial.println("\n❌ Échec de connexion au Wi-Fi. Redémarrage...");
        delay(3000);
        ESP.restart();
    }
}

// === Reconnexion WiFi en cas de perte ===
void reconnectWiFi() {
    static unsigned long lastReconnect = 0;
    if (millis() - lastReconnect > 30000) { // Tente de se reconnecter toutes les 30 secondes
        Serial.println("🔁 Tentative de reconnexion WiFi...");
        WiFi.reconnect();
        lastReconnect = millis();
    }
}

// === Serveur Web ===
void setupWebServer() {
    server.on("/", HTTP_GET, handleRoot);
    server.on("/command", HTTP_GET, handleCommand); // Pour les commandes simples et paramétrées (GET)
    server.on("/api/command", HTTP_POST, handleCommandPost); // Pour les commandes JSON (POST)
    server.on("/status", HTTP_GET, handleStatus);
    server.on("/stop", HTTP_GET, handleStop);
    server.on("/test", HTTP_GET, handleTest);
    server.on("/verify", HTTP_GET, handleVerify);
    server.on("/distance", HTTP_GET, []() {
    long d = measureDistanceCM();
    server.send(200, "text/plain", String(d));
});
    server.onNotFound(handleNotFound);
    Serial.println("✅ Routes Web configurées");
}

// === Routes serveur ===
void handleRoot() {
    String html = "<!DOCTYPE html><html><head><title>ESP8266 Smart Car - 4 Moteurs</title>";
    html += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
    html += "<style>body{font-family:Arial,sans-serif; text-align:center;} button{padding:10px 20px; font-size:16px; margin:5px;} .status{margin-top:20px; border:1px solid #ccc; padding:10px; display:inline-block;}</style>";
    html += "</head><body>";
    html += "<h1>🚗 Smart Car 4 Moteurs en ligne</h1>";
    html += "<p><strong>Configuration:</strong> 4 moteurs (2x2 en parallèle)</p>";
    html += "<p><strong>MODIFICATION:</strong> RIGHT_BACKWARD sur D7 (au lieu de D4)</p>";
    html += "<p><strong>IP:</strong> " + WiFi.localIP().toString() + "</p>";
    html += "<div class='status'>";
    // Ligne corrigée : conversion explicite en String pour la concaténation
    html += "<p><strong>Moteurs:</strong> " + String(motorsEnabled ? "Activés" : "Désactivés") + "</p>";
    html += "<p><strong>Dernière commande:</strong> " + lastCommand + "</p>";
    html += "<p><strong>Vitesse:</strong> " + String(motorSpeed) + "/255</p>";
    html += "</div><br>";
    html += "<p><button onclick=\"location.href='/verify'\">🔍 Vérifier état moteurs</button> ";
    html += "<button onclick=\"location.href='/stop'\">🛑 Arrêt d'urgence</button></p>";
    html += "<h2>Contrôles Rapides</h2>";
    html += "<p><button onclick=\"fetch('/command?cmd=forward')\">Avancer</button>";
    html += "<button onclick=\"fetch('/command?cmd=stop')\">Stop</button>";
    html += "<button onclick=\"fetch('/command?cmd=backward')\">Reculer</button></p>";
    html += "<p><button onclick=\"fetch('/command?cmd=left')\">Gauche</button>";
    html += "<button onclick=\"fetch('/command?cmd=right')\">Droite</button></p>";
    html += "<p><strong>Précis:</strong>";
    html += "<button onclick=\"let cm = prompt('Avancer de (cm):'); if(cm) fetch('/command?cmd=forward?cm=' + cm)\">Avancer CM</button>";
    html += "<button onclick=\"let deg = prompt('Tourner à droite de (degrés):'); if(deg) fetch('/command?cmd=rotate_right?angle=' + deg)\">Tourner Droite Deg</button>";
    html += "<button onclick=\"let deg = prompt('Tourner à gauche de (degrés):'); if(deg) fetch('/command?cmd=rotate_left?angle=' + deg)\">Tourner Gauche Deg</button>";
    html += "</p>";
    html += "</body></html>";
    server.send(200, "text/html", html);
}

void handleCommand() {
    String command = server.arg("cmd");
    if (command.length() == 0) {
        server.send(400, "text/plain", "Erreur: cmd manquant");
        return;
    }
    Serial.println("📥 Commande reçue: " + command);
    // D'abord, essayez de parser comme une commande précise (angle/cm)
    if (parseAndExecutePreciseCommand(command)) {
        lastCommand = command;
        lastCommandTime = millis();
        server.send(200, "text/plain", "OK: " + command);
    }
    // Sinon, exécutez comme une commande simple
    else if (executeCommand(command)) {
        lastCommand = command;
        lastCommandTime = millis();
        server.send(200, "text/plain", "OK: " + command);
    } else {
        server.send(400, "text/plain", "Commande inconnue ou invalide");
    }
}

void handleCommandPost() {
    if (!server.hasArg("plain")) {
        server.send(400, "application/json", "{\"error\":\"Pas de corps JSON\"}");
        return;
    }
    DynamicJsonDocument doc(1024);
    DeserializationError err = deserializeJson(doc, server.arg("plain"));
    if (err) {
        server.send(400, "application/json", "{\"error\":\"JSON invalide\"}");
        return;
    }
    String command = doc["command"];
    Serial.println("📥 Commande POST reçue: " + command);
    // Tente d'abord les commandes précises
    if (parseAndExecutePreciseCommand(command)) {
        lastCommand = command;
        lastCommandTime = millis();
        server.send(200, "application/json", "{\"status\":\"success\",\"command\":\"" + command + "\"}");
    }
    // Sinon, tente les commandes simples
    else if (executeCommand(command)) {
        lastCommand = command;
        lastCommandTime = millis();
        server.send(200, "application/json", "{\"status\":\"success\",\"command\":\"" + command + "\"}");
    } else {
        server.send(400, "application/json", "{\"error\":\"Commande inconnue ou invalide\"}");
    }
}

void handleStatus() {
    DynamicJsonDocument doc(1024);
    doc["device"] = "ESP8266-SmartCar-4Motors";
    doc["motors"] = "4 (2 gauches + 2 droits en parallèle)";
    doc["modification"] = "RIGHT_BACKWARD sur D7 (au lieu de D4)";
    doc["ip"] = WiFi.localIP().toString();
    doc["ssid"] = WiFi.SSID();
    doc["rssi"] = WiFi.RSSI();
    doc["last_command"] = lastCommand;
    doc["speed"] = motorSpeed;
    doc["uptime"] = millis();
    doc["motors_enabled"] = motorsEnabled;
    // Ajout de l'état des pins pour diagnostic
    doc["pin_states"]["left_forward"] = digitalRead(MOTOR_LEFT_FORWARD);
    doc["pin_states"]["left_backward"] = digitalRead(MOTOR_LEFT_BACKWARD);
    doc["pin_states"]["right_forward"] = digitalRead(MOTOR_RIGHT_FORWARD);
    doc["pin_states"]["right_backward"] = digitalRead(MOTOR_RIGHT_BACKWARD);
    String json;
    serializeJson(doc, json);
    server.send(200, "application/json", json);
}

void handleStop() {
    Serial.println("🛑 Arrêt d'urgence demandé via web");
    emergencyMotorStop();
    lastCommand = "stop";
    lastCommandTime = millis();
    server.send(200, "text/plain", "Arrêt d'urgence - 4 moteurs stoppés");
}

void handleTest() {
    Serial.println("🔧 Test des 4 moteurs demandé");
    testMotors();
    server.send(200, "text/plain", "Test 4 moteurs terminé");
}

void handleVerify() {
    Serial.println("🔍 Vérification état moteurs demandée via web");
    verifyMotorStates();
    String response = "État des pins moteurs:\n";
    response += "LEFT_FORWARD (D1): " + String(digitalRead(MOTOR_LEFT_FORWARD)) + "\n";
    response += "LEFT_BACKWARD (D2): " + String(digitalRead(MOTOR_LEFT_BACKWARD)) + "\n";
    response += "RIGHT_FORWARD (D3): " + String(digitalRead(MOTOR_RIGHT_FORWARD)) + "\n";
    response += "RIGHT_BACKWARD (D7): " + String(digitalRead(MOTOR_RIGHT_BACKWARD)) + " [NOUVEAU]\n";
    response += "Dernière commande: " + lastCommand;
    server.send(200, "text/plain", response);
}

void handleNotFound() {
    server.send(404, "text/plain", "Non trouvé");
}

// === Contrôle des 4 moteurs ===

// Fonction pour parser et exécuter les commandes avec paramètres
bool parseAndExecutePreciseCommand(String command) {
    if (!motorsEnabled) {
        Serial.println("⚠️ Moteurs désactivés - commande précise ignorée.");
        return false;
    }
    // Arrêt systématique avant toute nouvelle commande de mouvement précis
    stopMotors(); // Arrêter le robot avant d'exécuter une nouvelle commande
    delay(100);
    if (command.startsWith("forward?cm=")) {
        float cm = command.substring(command.indexOf("cm=") + 3).toFloat();
        Serial.print("Précis: Avancer de "); Serial.print(cm); Serial.println(" cm");
        moveDistanceCm(cm);
        return true;
    }
    else if (command.startsWith("slow_forward?cm=")) {
        float cm = command.substring(command.indexOf("cm=") + 3).toFloat();
        Serial.print("Précis: Avancer lentement de "); Serial.print(cm); Serial.println(" cm");
        setMotorSpeed(motorSpeed / 2);    // Réduire la vitesse temporairement
        moveDistanceCm(cm);
        setMotorSpeed(70); // Rétablir la vitesse normale après
        return true;
    }
    else if (command.startsWith("rotate_right?angle=")) {
        float angle = command.substring(command.indexOf("angle=") + 6).toFloat();
        Serial.print("Précis: Tourner à droite de "); Serial.print(angle); Serial.println(" degrés");
        rotateDegrees(angle); // Angle positif pour droite
        return true;
    }
    else if (command.startsWith("rotate_left?angle=")) {
        float angle = command.substring(command.indexOf("angle=") + 6).toFloat();
        Serial.print("Précis: Tourner à gauche de "); Serial.print(angle); Serial.println(" degrés");
        rotateDegrees(-angle); // Angle négatif pour gauche
        return true;
    }
    // Ajoutez d'autres commandes précises ici si nécessaire (ex: backward?cm=)
    return false; // Ce n'était pas une commande précise
}

// Pour les commandes simples sans paramètres
bool executeCommand(String command) {
    command.toLowerCase();
    // Pas de stop pour les commandes lentes
    bool isSlow = command == "slow_forward" || command == "very_slow_forward";
    if (!isSlow && command != "stop") {
        stopMotors();
        delay(100);
    }
    if (command == "forward")           { moveForward(); return true; }
    if (command == "slow_forward")      { setMotorSpeed(motorSpeed / 2); moveForward(); return true; }
    if (command == "very_slow_forward") { setMotorSpeed(60); moveForward(); return true; }
    if (command == "backward")          { moveBackward(); return true; }
    if (command == "left")              { turnLeft(); return true; }
    if (command == "right")             { turnRight(); return true; }
    if (command == "stop")              { stopMotors(); return true; }
    return false;
}

// Nouvelle fonction pour régler la vitesse des moteurs
void setMotorSpeed(int speed) {
    motorSpeed = constrain(speed, 0, 255); // S'assurer que la vitesse reste dans les bornes
    analogWrite(MOTOR_LEFT_PWM, motorSpeed);
    analogWrite(MOTOR_RIGHT_PWM, motorSpeed);
    Serial.print("Vitesse moteurs réglée à: "); Serial.println(motorSpeed);
}

void moveForward() {
    Serial.println("🔄 Avancer - 4 moteurs vers l'avant");
    digitalWrite(MOTOR_LEFT_FORWARD, HIGH);
    digitalWrite(MOTOR_LEFT_BACKWARD, LOW);
    digitalWrite(MOTOR_RIGHT_FORWARD, HIGH);
    digitalWrite(MOTOR_RIGHT_BACKWARD, LOW);
    analogWrite(MOTOR_LEFT_PWM, motorSpeed); // Utilise la variable global motorSpeed
    analogWrite(MOTOR_RIGHT_PWM, motorSpeed);
}

void moveBackward() {
    Serial.println("🔄 Reculer - 4 moteurs vers l'arrière");
    digitalWrite(MOTOR_LEFT_FORWARD, LOW);
    digitalWrite(MOTOR_LEFT_BACKWARD, HIGH);
    digitalWrite(MOTOR_RIGHT_FORWARD, LOW);
    digitalWrite(MOTOR_RIGHT_BACKWARD, HIGH);
    analogWrite(MOTOR_LEFT_PWM, motorSpeed);
    analogWrite(MOTOR_RIGHT_PWM, motorSpeed);
}

// *** FONCTIONS turnLeft() et turnRight() INVERSÉES ***
// Anciennement turnLeft()
void turnRight() { // Cette fonction est maintenant la logique pour tourner à droite
    Serial.println("🔄 Tourner droite (Correction appliquée)");
    digitalWrite(MOTOR_LEFT_FORWARD, LOW); // Roue gauche en arrière
    digitalWrite(MOTOR_LEFT_BACKWARD, HIGH);
    digitalWrite(MOTOR_RIGHT_FORWARD, HIGH); // Roue droite en avant
    digitalWrite(MOTOR_RIGHT_BACKWARD, LOW);
    analogWrite(MOTOR_LEFT_PWM, motorSpeed);
    analogWrite(MOTOR_RIGHT_PWM, motorSpeed);
}

// Anciennement turnRight()
void turnLeft() { // Cette fonction est maintenant la logique pour tourner à gauche
    Serial.println("🔄 Tourner gauche (Correction appliquée)");
    digitalWrite(MOTOR_LEFT_FORWARD, HIGH); // Roue gauche en avant
    digitalWrite(MOTOR_LEFT_BACKWARD, LOW);
    digitalWrite(MOTOR_RIGHT_FORWARD, LOW); // Roue droite en arrière
    digitalWrite(MOTOR_RIGHT_BACKWARD, HIGH);
    analogWrite(MOTOR_LEFT_PWM, motorSpeed);
    analogWrite(MOTOR_RIGHT_PWM, motorSpeed);
}
// *** FIN DES FONCTIONS turnLeft() et turnRight() INVERSÉES ***

void stopMotors() {
    Serial.println("🛑 Arrêt SANS mouvement (frein passif)");
    analogWrite(MOTOR_LEFT_PWM, 0);
    analogWrite(MOTOR_RIGHT_PWM, 0);
    digitalWrite(MOTOR_LEFT_FORWARD, LOW);
    digitalWrite(MOTOR_LEFT_BACKWARD, LOW);
    digitalWrite(MOTOR_RIGHT_FORWARD, LOW);
    digitalWrite(MOTOR_RIGHT_BACKWARD, LOW);
    delay(100);
    Serial.println("✅ Moteurs arrêtés + vitesse remise à 70");
}

void testMotors() {
    Serial.println("🔧 Test séquentiel des 4 moteurs");
    int originalSpeed = motorSpeed; // Sauvegarder la vitesse actuelle
    setMotorSpeed(70); // Vitesse de test
    Serial.println("  → Avancer");
    moveForward();
    delay(800);
    stopMotors(); delay(200);
    Serial.println("  → Reculer");
    moveBackward();
    delay(800);
    stopMotors(); delay(200);
    Serial.println("  → Gauche (corrigé)");
    turnLeft();
    delay(400);
    stopMotors(); delay(200);
    Serial.println("  → Droite (corrigé)");
    turnRight();
    delay(400);
    stopMotors(); delay(200);
    // Test des commandes précises
    Serial.println("  → Avancer de 20 cm (précis)");
    moveDistanceCm(20);
    delay(500); // La fonction est bloquante, mais laisse un délai pour l'observation
    Serial.println("  → Tourner à droite de 45 degrés (précis)");
    rotateDegrees(45);
    delay(500);
    Serial.println("  → Tourner à gauche de 90 degrés (précis)");
    rotateDegrees(-90); // Angle négatif pour gauche
    delay(500);
    Serial.println("  → Arrêt final");
    stopMotors();
    Serial.println("✅ Test terminé");
    setMotorSpeed(originalSpeed); // Restaurer la vitesse d'origine
}

void checkCommandTimeout() {
    // Le timeout s'applique uniquement aux commandes de mouvement continu (forward, left, etc.)
    // Il ne doit PAS arrêter une commande de mouvement précis (moveDistanceCm, rotateDegrees)
    // car ces dernières sont conçues pour s'arrêter d'elles-mêmes après avoir parcourir la distance/l'angle.
    // Nous allons adapter cette logique.
    // Ajout d'un flag ou vérification plus précise serait mieux que de se baser uniquement sur lastCommand
    // Pour l'instant, on s'assure que les commandes précises ne sont pas coupées.
    if (lastCommandTime > 0 && millis() - lastCommandTime > 8000 && lastCommand != "stop" &&
    !lastCommand.startsWith("forward?cm=") &&
    !lastCommand.startsWith("rotate_right?angle=") &&
    !lastCommand.startsWith("rotate_left?angle=") &&
    lastCommand != "very_slow_forward")
{
    Serial.println("⏰ Timeout sécurité - Arrêt automatique des commandes continues");
    emergencyMotorStop();
    lastCommand = "stop";
}
}

void checkObstacleDistance() {
    static unsigned long lastCheck = 0;
    const unsigned long OBSTACLE_INTERVAL = 150;    // toutes les 150ms
    if (millis() - lastCheck < OBSTACLE_INTERVAL) return;
    lastCheck = millis();
    long d = measureDistanceCM();    // Distance en cm
    // Si distance valide, et voiture pas déjà à l'arrêt
    if (d > 0 && d < 300 && lastCommand != "stop") {
        if (d <= 30) {
            Serial.print("🛑 Obstacle détecté à ");
            Serial.print(d);
            Serial.println(" cm – arrêt automatique");
            emergencyMotorStop();
            lastCommand = "stop";
        }
    }
}

void updateStatusLED() {
    static unsigned long lastBlink = 0;
    static bool state = false;
    if (WiFi.status() == WL_CONNECTED) {
        if (millis() - lastBlink > 800) { // Clignote lentement quand connecté
            state = !state;
            digitalWrite(STATUS_LED, state ? LOW : HIGH);
            lastBlink = millis();
        }
    } else {
        digitalWrite(STATUS_LED, LOW); // Éteinte ou clignote rapidement si non connecté (selon WiFiManager)
    }
}
void setupHCSR04() {
    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);
    digitalWrite(TRIG_PIN, LOW);
    delay(50);
}

long measureDistanceCM() {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
    long duration = pulseIn(ECHO_PIN, HIGH, 25000); // Timeout 25ms (~4m max)
    long distance = duration * 0.034 / 2;
    return distance;
}