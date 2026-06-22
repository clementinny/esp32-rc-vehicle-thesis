# ESP32 RC Vehicle Thesis Project

Acest repository conține codul sursă utilizat pentru lucrarea de diplomă „Proiectarea și implementarea unui vehicul RC inteligent bazat pe ESP32, cu telemetrie și transmisie video FPV”.

Proiectul este format din două subsisteme principale:

* vehiculul RC, realizat cu modul ESP32-S3-CAM;
* telecomanda dedicată, realizată cu modul ESP32-WROOM-32U.

Vehiculul utilizează comunicație ESP-NOW pentru primirea comenzilor și transmiterea datelor de telemetrie. Pentru transmisia video FPV, modulul ESP32-S3-CAM creează o rețea Wi-Fi locală și pune la dispoziție cadre JPEG printr-un server HTTP.

## Structura repository-ului

* `vehicle_esp32_s3_cam/` — codul sursă pentru vehicul;
* `remote_esp32_wroom/` — codul sursă pentru telecomandă;
* `docs/` — documentație auxiliară privind conexiunile și bibliotecile utilizate.

## Funcții principale

* control diferențial al motoarelor DC;
* comunicație wireless prin ESP-NOW;
* transmiterea datelor de telemetrie către telecomandă;
* afișarea datelor pe display TFT;
* transmisie video FPV prin Wi-Fi și HTTP;
* control LED RGB;
* funcție de rotație pe loc;
* claxon și redare sunete prin amplificator I2S;
* protecție la obstacole cu senzor VL53L0X;
* monitorizare temperatură, umiditate, mișcare și viteză.

## Observație

Proiectul reprezintă un prototip experimental realizat pentru testarea funcțiilor hardware și software ale unui vehicul RC inteligent. Implementarea este realizată în scop educațional și de cercetare aplicată.
