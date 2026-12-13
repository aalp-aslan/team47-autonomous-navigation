# Entegrasyon Adımları ve Testler

Kart gelmeden yapılanlar simülatörle doğrulandı (`logs/sim_*`). Aşağıdakiler **gerçek kartta** yapılacak; her adım `logs/` altına zaman damgalı dosya yazar, raporun Ek D'si ve §7 tablosu bu dosyalardan doldurulur.

## 0. Kurulum (bir kez)
- Python 3.10+ (Windows'ta python.org sürümü, tkinter dahil gelir). Ek paket gerekmez.
- Firmware: `firmware/Team47_Firmware_Integration/` Arduino IDE ile karta yüklenir.
- Bilgisayar `RobotESP32` Wi-Fi ağına bağlanır (şifre `robot1234`). Bu ağda internet yok, normal.

## 1. Bağlantı kontrolü
Tarayıcıda `http://192.168.4.1/api/v1/status` açılmalı. Ya da:
```
python desktop/team47_desktop_app.py
```
*Wi-Fi Bağlan* → panelde `Wi-Fi OK` ve encoder değerleri görünmeli. Sürüş yöntemi: **WASD köprüsü (mevcut firmware)**.

## 2. Motor çalışırken STOP testi (R8/R9) — tek kişi yeterli
**Tekerlekler yere değmeyecek.** Script telefonun yerine tuşa basılı tutmayı kendisi yapar:
```
python tools/stop_test.py --trials 3
```
Her denemede: 2 s ileri sürer → `POST /api/v1/stop` → 1,5 s boyunca "tuş hâlâ basılı" gibi tekrar yollar.
Geçme şartı: stop 200 + `acknowledged/motor_control_available = True`, sonra `motor_state=stopped`, `stop_reason=api_stop`, tekrar komutlar **409**, encoder'lar duruyor. Çıktı: `logs/stop_test_*.txt/.csv`. Tekerleklerin durduğunu gözle de doğrula, video çek.

## 3. Encoder kalibrasyonu (konum hesabı bunlarsız yanlış çıkar)
`desktop/team47_desktop_app.py` en üstteki kalibrasyon sabitleri (`WHEEL_RADIUS_M`, `WHEELBASE_M`, `TICKS_PER_REV_L/R`):
1. `TICKS_PER_REV_L` / `TICKS_PER_REV_R`: tekerleği elle tam 10 tur çevir, status'taki tick farkını 10'a böl (iki teker ayrı).
2. `WHEEL_RADIUS_M`: kumpasla ölçülen çapın yarısı.
3. `WHEELBASE_M`: iki tekerleğin yere değdiği noktalar arası.
4. Kontrol: yerde 1,00 m düz sür (WASD), metre ile ölç, hesaplanan mesafeyle karşılaştır; fark varsa `WHEEL_RADIUS_M`'yi oranla düzelt. Sonra yerinde 360° dön, fark varsa `WHEELBASE_M`'yi düzelt.

> Deniz'in ilk ölçümünde sol/sağ toplam tick **17688 / 7912** geldi. Aynı süre iki teker döndüyse bu fark çok büyük: tekerlerden biri farklı hızda dönüyor ya da bir encoder parazitten fazla/az sayıyor (8 kHz PWM yakınında kablo, debounce yok). Tekerlekler havadayken `stop_test.py` çıktısındaki "sürüşte ticks L/R" değerlerine bakın; script %30'dan büyük farkta uyarı verir.

## 4. Rota → robot (Arif'in rotası)
1. Uygulamada harita 1, başlangıç A, hedef B (kısa, düz) → *Rota Planla* → *Sürüşü Başlat*.
2. Robot A'ya, A'nın yönüne (0°) bakacak şekilde yerleştirilir.
3. Her adım sonunda log: plan noktası, tahmini konum, fark (mm). Sonunda robotun gerçek yerini metreyle ölçüp yazın.
4. Sonra A→C (dönüşlü rota). IMU bağlanınca aynı test tekrar: yön hatası belirgin düşmeli.

## 5. Bağlantı kopması (R7)
Sürüş sırasında bilgisayarın Wi-Fi'ını kapatın. Beklenen: robot ≤ 500 ms içinde durur (firmware zaman aşımı), uygulama `STOPPED - LINK LOSS` gösterir. Wi-Fi açılınca *Hatayı Gider* → durum STOPPED kalmalı, yeni başlatma gerekmeli (R9).

## 6. Engel (R6) — mesafe sensörü bağlanınca
Düz giderken önüne kutu koyun. `distance_mm < 150` olduğunda uygulama durdurmalı: `STOPPED - OBSTACLE DETECTED`.

## Rapor §7.2 için eklenecek donanım testleri (sonuçlar ölçülünce)

| Test | Req. | Prosedür | Hedef | Kanıt |
|---|---|---|---|---|
| T8-HW | R8, R9 | `stop_test.py`, 3 deneme, tekerlekler havada | Stop 200/True/True, tekrar komut 409, encoder durur | `logs/stop_test_*` |
| T7-HW | R7 | Sürüşte laptop Wi-Fi kapatılır | Motor ≤ 500 ms'de durur, UI LINK LOSS | telemetri CSV + video |
| T5-HW | R5 | A→B ve A→C rotası yerde | Her hareket ≤ 200 mm, hedefte konum hatası ölçülür | telemetri CSV + metre ölçümü |
| T6-HW | R6 | Önüne engel konur | < 150 mm'de durur | telemetri CSV |
