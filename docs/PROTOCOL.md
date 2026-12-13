# ESP32 ↔ Masaüstü Mesaj Formatı (API v1)

Ağ: ESP32 Wi-Fi erişim noktası `RobotESP32` (şifre `robot1234`), adres `http://192.168.4.1`, port 80.
Masaüstü her zaman istemcidir; robot kendiliğinden veri göndermez, masaüstü sorarak okur.

## Uç noktalar

| Uç nokta | Metot | Ne işe yarar | Başarılı yanıt | Diğer yanıtlar | Firmware'de |
|---|---|---|---|---|---|
| `/api/v1/status` | GET | Durum + sensör verisi | 200 JSON (aşağıda) | – | var |
| `/api/v1/stop` | POST | Acil durdurma (R8). PWM sıfırlanır, manuel sürüş kilitlenir | 200 `{"acknowledged":true,"motor_control_available":true}` | 503 `pwm_unavailable` | var |
| `/move?dir=w\|a\|s\|d\|x[&start=1]` | GET | İleri / sola dön / geri / sağa dön / dur. Hareket sürerken **en geç 500 ms'de bir tekrar** gönderilmeli. `start=1` = yeni basış | 200 `OK` | 409 stop/timeout sonrası kilit, 400 geçersiz yön, 503 PWM yok | var |
| `/api/v1/move` | POST | **Önerilen.** ESP32 tarafında kapalı döngü segment: `{"seq":12,"turn_deg":-45.0,"distance_mm":180}` | 202 `{"accepted":true,"seq":12}` | 422 `distance_mm > 200`, 409 kilitli | **yok (öneri)** |

## Durum yanıtı (`GET /api/v1/status`)

```json
{
  "mode": "manual",
  "hardware_ready": true,
  "stop_requested": false,
  "uptime_ms": 135342,
  "left_ticks": 17688,
  "right_ticks": 7912,
  "yaw_deg": null,
  "distance_mm": null,
  "servo_angle_deg": null,
  "motor_state": "stopped",
  "stop_reason": "api_stop",
  "last_seq": 0
}
```

| Alan | Tip / birim | Not |
|---|---|---|
| `left_ticks`, `right_ticks` | uint32, darbe | Toplam sayaç, **işaretsiz** (tek kanal encoder, yön yok) |
| `yaw_deg` | float derece / null | IMU yönü. **Kural: saat yönü tersine pozitif**, harita +x ekseni = 0° |
| `distance_mm` | float mm / null | Ön mesafe sensörü; menzil dışında null |
| `servo_angle_deg` | float derece / null | 90° = ileri bakıyor |
| `motor_state` | string | `moving` / `stopped` / `unavailable` |
| `stop_reason` | string | `none`, `idle`, `api_stop`, `manual_stop`, `command_timeout`, `invalid_command`, `pwm_unavailable` (+ öneri: `segment_done`, `obstacle`) |
| `last_seq` | uint32 | **Önerilen.** Son tamamlanan `/api/v1/move` komutunun numarası |
| `drive_dir` | string | **Önerilen.** O an uygulanan WASD yönü (`w/a/s/d/x`). Varsa telefonla elle sürerken de masaüstü haritası robotu doğru izler (encoder yön bilmediği için gerekli) |

## Firmware tarafı için öneriler (konuşalım)

1. **`/api/v1/move` ekleyelim.** Masaüstü şu an WASD uç noktasıyla encoder'ı kendisi takip ederek sürüyor (çalışıyor ama Wi-Fi gecikmesi kadar fazla dönüyor/gidiyor). ESP32'de encoder kesmesine göre durmak çok daha hassas olur. Mesaj: `seq`, `turn_deg` (+ sola / − sağa, yerinde), `distance_mm` (0–200). Biri sıfır olur; masaüstü dönüşü ve düz gidişi ayrı komut olarak yollar.
2. `/api/v1/move` için de **zaman aşımı**: hareket sırasında 1 s boyunca hiç `status` isteği gelmezse dur (`stop_reason: "command_timeout"`). WASD'deki 500 ms kuralının karşılığı.
3. `last_seq` alanını status'a ekle, segment bitince `motor_state: "stopped"`, `stop_reason: "segment_done"`.
4. Engel firmware'de de kontrol edilsin: `distance_mm < 150` ve servo ileri bakıyorsa dur, `stop_reason: "obstacle"`.
5. Arif'in v3 taslağındaki `/api/v1/segment {step_id, length_m, heading_deg}` yerine `/api/v1/move` kullanıldı: mutlak `heading_deg` ESP32'nin harita yönünü bilmesini gerektirir (IMU yokken bilemez); göreli `turn_deg` + `distance_mm` ile ESP32 yalnızca encoder'a bakarak uygulayabilir.
6. Status'a `drive_dir` (son uygulanan WASD yönü, firmware'deki `lastLoggedCommand`) eklenirse boşta elle sürüş de haritada izlenir.
7. `yaw_deg` işareti: saat yönü tersine pozitif olsun (masaüstü haritası öyle). Ters gelirse masaüstünde tek satırla çeviririz, ama baştan sabitleyelim.
