# Robot bipède à deux roues

Prototype Arduino pour ESP32-S3, basé sur les sources du 9 juillet 2026.

## État du prototype

La boucle principale pilote les deux roues avec SimpleFOC. Toutes les 10 ms, elle lit le MPU6050 et la vitesse des roues, puis calcule une consigne PID qui tient compte de l’axe vertical du joystick Wi-Fi. Les deux roues reçoivent la même consigne. Les fonctions CAN des hanches sont présentes mais ne sont pas appelées.

**Avant tout essai motorisé**, prévoir une coupure indépendante et vérifier le comportement en cas de perte de connexion. Dans Main.ino, les appels à watchdog() et cleanup_clients() sont commentés. La fonction watchdog() remet les commandes au neutre après 500 ms et ne prévoit pas encore d’arrêt explicite des moteurs. Aucun essai physique n’est attesté par cette archive.

## Préparer la compilation

1. Installer le cœur Arduino ESP32 et les bibliothèques ci-dessous. Sélectionner ESP32S3 Dev Module, USB CDC On Boot activé, flash 4 Mo et PSRAM désactivée.
2. Dans Firmware/Main, copier wifi_config.h.example sous le nom wifi_config.h. Choisir le nom du point d’accès et un mot de passe unique de 8 à 63 caractères, puis retirer la ligne static_assert. Garder ce fichier local. Pour le test Wi-Fi, répéter dans Tests/WifiControllerTest.
3. Ouvrir Firmware/Main/Main.ino dans Arduino IDE et cliquer sur Vérifier. Chaque sous-dossier de Tests contient un sketch indépendant pour le CAN, la commande Wi-Fi, le capteur magnétique, l’accéléromètre ou le moteur FOC.

Versions relevées sur le poste de développement

- ESP32 3.3.8, Simple FOC 2.4.0, PID 1.2.0, ODriveArduino 0.10.9
- Adafruit MPU6050 2.2.9, Adafruit Unified Sensor 1.1.15, Adafruit BusIO 1.17.4
- ArduinoJson 7.4.3, Async TCP 3.4.10, ESP Async WebServer 3.11.2

## Broches relevées dans le firmware

| Fonction | GPIO |
| --- | --- |
| MPU6050 | SDA 48, SCL 21 |
| SPI des capteurs AS5048 | SCK 6, MISO 7, MOSI 5, CS 4 et 15 |
| Roue 1 | PWM 37, 38, 39 |
| Roue 2 | PWM 46, 9, 10 et enable 11 |
| CAN TWAI | TX 43, RX 44 |

Ces affectations sont extraites du code. Le schéma électrique reste à documenter.

## Provenance

Le code CAN reprend des éléments du [guide Arduino ODrive](https://docs.odriverobotics.com/v/latest/guides/arduino-can-guide.html). Vérifier les conditions de réutilisation et les mentions à conserver avant diffusion publique. Aucune licence n’a été choisie pour cette copie.
