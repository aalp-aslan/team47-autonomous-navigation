# Team 47 – Otonom Mobil Robot Navigasyonu

ESP32 tabanlı diferansiyel sürüşlü robot + Python/Tkinter masaüstü navigasyon uygulaması.

```
firmware/
  Team47_Firmware_Integration/   WASD, filtreli encoder, IMU, ToF ve masaüstü HTTP API
  Team47_Firmware_Bench/         donanımsız başlangıç firmware'i
desktop/
  team47_desktop_app.py          ANA UYGULAMA: harita, köşe korumalı A*, R1/R2 testleri (Arif)
                                 + ESP32 bağlantısı, rota yürütme, konum tahmini (bunu çalıştırın)
  esp32_link.py                  HTTP istemcisi, simülatör, telemetri CSV kaydı
  odometry.py                    encoder/IMU -> konum tahmini (kalibrasyon: ana uygulamanın en üstü)
  route_commands.py              rota segmentleri -> dön/sür komutları, Dur-Ölç-Güncelle
tools/
  stop_test.py                   motor çalışırken STOP testi (gerçek kart)
  sim_integration_test.py        donanımsız uçtan uca test
  mock_esp32.py                  sahte ESP32 HTTP sunucusu
docs/
  PROTOCOL.md                    ESP32 <-> masaüstü mesaj formatı
  INTEGRATION.md                 entegrasyon adımları ve donanım testleri
logs/                            zaman damgalı test/telemetri kayıtları
```

## Hızlı başlangıç
```
python desktop/team47_desktop_app.py          # arayüz (açılışta simülatör)
python tools/sim_integration_test.py          # kartsız uçtan uca test
python tools/stop_test.py                     # kart + RobotESP32 Wi-Fi gerekli, tekerlekler havada
```
Python 3.10+, yalnızca standart kütüphane.

## 13 Aralık 2026 fiziksel test sürümü

Arduino IDE'de ESP32 Dev Module ve Adafruit VL53L0X 1.2.5 ile ana firmware
derlenebilir. Sude Tekden bu sürümü kendi bilgisayarında ESP32 Arduino 4.0.0
ile yükledi. Encoder pinleri sol GPIO33 ve sağ GPIO32, I2C pinleri SDA GPIO21
ve SCL GPIO22 olarak ayarlı.

- Masaüstü uygulaması: `python desktop/team47_desktop_app.py`
- STOP testi: `python tools/stop_test.py --trials 3`
- Komut kesilme testi: `python tools/Team47_Komut_Kesilme_Testi.py`

Fiziksel motor testlerini tekerlekler sabit bir destek üzerinde havadayken
ve motor pil anahtarına erişilebiliyorken çalıştırın. Simülatör ve mock
kayıtları `logs/` altında kendi adlarıyla yer alır. Fiziksel deneme
kanıtları teknik raporun Appendix D bölümündedir.

Gerçek prototipte manuel kontrol, durma, bağlantı kesilmesine tepki ve
masaüstündeki canlı ToF engel tepkisi gözlendi. Sol encoder sayımı ve
odometri kalibrasyonu açıktır. Zemindeki otonom rota ve hareketli
engel testleri tamamlanmadı.
