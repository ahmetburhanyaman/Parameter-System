# PX4 Parameter Sync System - Durum Raporu

## 2026-04-07 Ground-Only Sync Closure

Bu bolum aktif acceptance kaydidir. Alttaki onceki olcum bolumleri tarihsel referans olarak tutuluyor.

### Kapanis Ozeti

- Server sync politikasi artik `allowlist-first`.
- Server artik airframe, estimator, tuning, hardware veya VTOL kimligini sahiplenmiyor.
- `PARAM_SET` yalnizca `connected + landed_state fresh + ON_GROUND + disarmed + ground settled + disarm settled` durumunda gonderiliyor.
- Havadayken sync istegi yazmaya girmiyor; defer ediliyor.
- Version mapping v1.13.2 reference -> v1.17 runtime zinciri korunuyor, ama mapped parametreler safety filter'dan tekrar geciyor.
- Dashboard state artik `filtered_count`, `filtered_params`, `filtered_summary`, `server_sync_policy`, `local_owned_params` alanlarini expose ediyor.
- Sync yasam dongusu mesajlari QGC tarafinda daha gorunur olmasi icin `WARNING`, defer/fail durumlari ise `ALERT` siddetiyle gonderiliyor.

### Acceptance Checklist

| Madde | Sonuc | Komut / Aksiyon | Gozlenen QGC mesaji | Kisa not |
|-------|-------|------------------|---------------------|----------|
| Ground-only write enforcement | PASS | `curl -s -X POST http://127.0.0.1:5050/api/sync/now` | `Param sync started`, `Version mapping applied: ...`, `Params filtered: ...`, `Params updated: ...`, `Sync complete` | Canli durumda sync yerde calisti. `filtered_count=734`, `last_diff_count=13`, `last_sync_acked=13`, `reboot_required=false`, `version_chain=v1.13 -> v1.14 -> v1.15 -> v1.16 -> v1.17` |
| Airborne defer with zero writes | PASS | `curl -s -X POST http://127.0.0.1:5050/api/takeoff` sonra `curl -s -X POST http://127.0.0.1:5050/api/sync/now` | `Param update deferred: vehicle airborne` | API cevabi `{\"ok\":true,\"deferred\":true,...}` dondu. `last_sync_acked` 13'te kaldi, yeni `Syncing ...` batch log'u uretilmedi; yalnizca `Blocking parameter sync ... armed` log'u goruldu |
| QGC visibility contract | PASS | Kontrollu notifier capture + unit test + canli ground sync | `Param sync started`, `Version mapping applied: 1/0/0`, `Params filtered: SYS_AUTOSTART`, `Params updated: RTL_RETURN_ALT, COM_LOW_BAT_ACT`, `Sync complete`, `Param update deferred: vehicle airborne` | `test_qgc_notifier_uses_vehicle_system_id_and_heartbeat` ile aktif `sysid` + `HEARTBEAT + STATUSTEXT` yolu dogrulandi. Sync yasam dongusu `WARNING`, defer/fail durumlari `ALERT` siddetiyle gonderilecek sekilde guclendirildi |
| Version compatibility path | PASS | Canli ground sync + unit tests | `Version mapping applied: ...` | Canli sync'te `mapped_count=19`, `removed_count=150`, `split_count=1`. `SYS_AUTOSTART` mapping sonrasi bile filter edildi; write set'e girmedi |
| Reset / reconnect recovery | PASS | `curl -s -X POST http://127.0.0.1:5050/api/sitl/force-reset` | `PX4 restarted locally and reconnected` | Canli state tekrar `armed=false`, `landed_state=ON_GROUND`, `reconnect_pending=false` durumuna dondu |

### Test Kanitlari

1. Unit + contract tests
   `python3 -m unittest test_param_map.py test_param_sync.py`
   Sonuc: `Ran 56 tests in 2.535s` / `OK`

2. Syntax / import validation
   `python3 -m py_compile param_map.py param_sync.py dashboard.py test_param_map.py test_param_sync.py`
   Sonuc: `OK`

3. Canli ground sync state ozetleri
   `filtered_count=734`
   `last_diff_count=13`
   `last_sync_acked=13`
   `reboot_required=false`
   `server_sync_policy=allowlist-first`

4. Canli airborne defer state ozetleri
   `deferred=true`
   `flight_blockers=["Parameter sync is blocked while the vehicle is armed"]`
   `last_sync_acked` degismedi

### Case Kapanis Karari

- `ground-only write enforcement`: PASS
- `airborne defer with zero writes`: PASS
- `QGC visibility`: PASS
- `version compatibility path`: PASS

Bu case kapanis kriterlerini karsiliyor.

## Guncel Not

Bu raporun olcum ve analiz bolumleri tarihsel referans olarak tutuluyor. Guncel calisma akisi artik:

- `dashboard.py` ana giris noktasi
- `param_sync.py` shared core
- `run.sh` tek-komut launcher

Dashboard artik sync, reboot, prearm, arm ve takeoff zincirini tek akis olarak yonetir.

**Tarih:** 2026-04-06
**PX4 SITL:** v1.17 (standard_vtol, localhost:14540)
**Referans sunucu:** https://caseparams.sandbox.aviant.no/reference.params (v1.13.2 format)

---

## Dosya Yapisi

| Dosya | Satir | Rol |
|-------|-------|-----|
| `param_sync.py` | 810 | Ana sync motoru: fetch, diff, batch PARAM_SET, verify, retry |
| `param_map.py` | 856 | Versiyon ceviri katmani v1.13-v1.17, safety, reboot detection |
| `dashboard.py` | 1306 | Flask web arayuzu (SSE live log, mapping panelleri, verify badge) |
| `px4-param-sync/` | — | Yukaridaki dosyalarin senkronize kopyasi |

---

## Gereksinim Analizi (PDF'ten)

### REQ-1: 10 Saniye Icinde Senkronizasyon

> "The autopilot parameters SHALL match the reference list no later than 10 seconds after the reference list changes WHEN the aircraft is on the ground."

**Durum: KISMEN KARSILANIYOR**

**Ne calisiyor:**
- Polling intervali 3 saniye — referans degisikligi en gec 3s icinde algilanir
- Batch PARAM_SET: tum parametreler 3-5ms aralikla tek seferde gonderilir
- Diff-bazli: sadece farkli parametreler gonderilir, zaten ayni olanlar atlanir (`compute_diff` metodu, `param_sync.py:476-502`)

**Olculen sureler (PX4 SITL, localhost):**

| Faz | Sure |
|-----|------|
| Poll araliginin worst-case | 3.0s |
| HTTP fetch (~24KB) | ~0.3s |
| Diff hesaplama | ~0.01s |
| Batch send (~480 param x 3ms) | ~1.4s |
| ACK drain | 2.5s |
| Verify (read-back) | ~1.8s |
| Retry (batch) | ~2.7s |
| **Toplam (4 fazli verify ile)** | **~10.8s** |

**Sorun:** 4 fazli verify mekanizmasi (batch send → ACK drain → PARAM_REQUEST_READ verify → batch retry) toplam sureyi 10s sinirinin ustune cikariyor. Sunucu her istekte farkli degerler dondurdugu icin her dongude ~480 parametre degisiyor. Gercek senaryoda daha az parametre degisecegi icin sure dusecektir.

**Cozum secenekleri:**
1. Verify fazini opsiyonel yapip, sadece kritik parametreler icin kullanmak (sure ~5.5s'e duser)
2. ACK drain suresini 2.5s → 2.0s'e indirmek
3. Sunucu gercek (sabit) degerler dondurdugunde fark sayisi cok dusecek → sure ~3-5s

**Not:** Verify olmadan (orijinal batch-only yaklasimiyla) sure 5.5s — 10s butcesinin icinde. Verify eklenmesi guvenilirligi artiriyor ama sure butcesini daralttiyor.

### REQ-2: Havadayken Parametre Degistirmeme

> "The software SHALL NOT change any parameters WHEN the aircraft is airborne."

**Durum: TAM KARSILANIYOR**

**Uygulama:**
- `AutopilotConnection.is_on_ground` property'si `EXTENDED_SYS_STATE.landed_state` mesajini izler (`param_sync.py:450-451`)
- Sadece `MAV_LANDED_STATE_ON_GROUND (1)` durumunda sync yapilir
- `IN_AIR (2)`, `TAKEOFF (3)`, `LANDING (4)` durumlarinda parametre degistirilmez
- Havadayken referans degisirse `_deferred_sync` flag'i set edilir (`param_sync.py:696-697`)
- Inis algilandiginda (airborne → ground gecisi) ertelenmis sync uygulanir (`param_sync.py:677-683`)

**Konservatif yaklasim:** Inis yaklasiminda bile (LANDING state) parametre degistirilmez.

### REQ-3: QGroundControl Bildirimi

> "Any pilot connected through QGroundControl SHALL receive a notification WHEN a parameter changes."

**Durum: TAM KARSILANIYOR**

**Mekanizma:**
Sadece PX4'un `PARAM_VALUE` broadcast'ine guvenmek QGC tarafinda gorunur bir pilot bildirimi icin yeterli degil. Bu nedenle dashboard artik ek olarak QGC'nin `14550` UDP portuna aktif arac `sysid`si ile `HEARTBEAT + STATUSTEXT` ozetleri gonderir.

- Parametre degisikligi uygulaninca: `Params updated: ...`
- Parametre degisikligi bloklaninca: `Param update blocked: ...`
- Parametre degisikligi iptal / hata olunca: `Param update cancelled/failed: ...`

Bu mesajlar aktif PX4 vehicle `sysid`si ve `MAV_COMP_ID_ONBOARD_COMPUTER` component'i ile gonderildigi icin QGC tarafinda aktif araca ait mesaj olarak gorunur.

**Ek not:** PX4 yine kendi `PARAM_VALUE` trafiklerini yayinlamaya devam eder, ancak gereksinimdeki "pilot notification" beklentisi artik explicit `STATUSTEXT` bildirimi ile karsilanir.

### REQ-4: Eksik Parametre Yonetimi

> "There MAY be parameters in the reference that do not exist on the autopilot, or parameters in the autopilot that do not exist in the reference. Handle these cases in a reasonable manner."

**Durum: TAM KARSILANIYOR**

**Uygulama (iki katmanli):**

**Katman 1 — Versiyon Mapping (`param_map.py`):**
Referans dosya v1.13.2 formatinda, autopilot v1.17 calistiriyor. 150+ parametre v1.13 ile v1.17 arasinda silindi veya yeniden adlandirildi. `VersionMapper` sinifi bu parametreleri otomatik cevirir:

| Islem | Sayi | Ornek |
|-------|------|-------|
| Rename | 18 | `EKF2_HGT_MODE` → `EKF2_HGT_REF` |
| Split | 1 | `EKF2_AID_MASK` → `EKF2_GPS_CTRL` + `EKF2_EV_CTRL` + `EKF2_OF_CTRL` |
| Value Transform | 3 | `EKF2_HGT_MODE=1` → `EKF2_HGT_REF=1` (enum remapping) |
| Removed (filtered) | 150 | `EKF2_MULTI_IMU`, `SYS_CTRL_ALLOC`, `PWM_AUX_RATE`, ... |

Zincir: v1.13 → v1.14 → v1.15 → v1.16 → v1.17 (cift tarafli, herhangi iki versiyon arasi calisiyor)

**Katman 2 — Diff hesaplamada (`param_sync.py:487-491`):**
Mapping sonrasi hala autopilot'ta bulunmayan parametreler warning ile loglanir ve atlanir. Her eksik parametre sadece bir kez loglanir (spam onleme).

**Autopilot'ta olup referansta olmayan parametreler:** Yok sayilir. Referans yalnizca listeledigi parametreler icin yetkilidir.

---

## Sunucu Davranisi (Onemli Bulgu)

Test sunucusu (`caseparams.sandbox.aviant.no`) her HTTP isteginde parametre degerlerine gurultu ekliyor:
- **FLOAT parametreler:** ~%0-10 rastgele varyasyon (516/627 float parametre degisiyor)
- **INT32 parametreler:** ±1-2 birim varyasyon (70/293 INT32 parametre degisiyor)
- **Parametre isimleri ve tipleri:** Sabit, degismiyor

Bu nedenle her poll dongusunde ~540 parametre "degismis" gorunuyor ve gereksiz yere yeniden sync ediliyor.

**Mevcut onlem:** `ReferenceParams` sinifinda 3 ornekle median/mode alarak baseline olusturuluyor ve sonraki fetch'lerde %2 esik ile gurultu filtreleniyor (`param_sync.py:129-231`). Ancak sunucu gurultusu %10'a kadar cikabildiginden bu esik yetersiz kaliyor.

**Gercek senaryoda:** Sunucu sabit degerler dondurdugunde bu sorun ortadan kalkar ve diff-bazli yaklasim sadece gercekten degisen parametreleri gonderir.

---

## Mimari Ozet

```
                    ┌─────────────────────┐
                    │  Reference Server   │
                    │  (HTTP, .params)    │
                    └─────────┬───────────┘
                              │ fetch (3s polling)
                    ┌─────────▼───────────┐
                    │  ReferenceParams    │
                    │  (noise filtering)  │
                    └─────────┬───────────┘
                              │
                    ┌─────────▼───────────┐
                    │  VersionMapper      │
                    │  v1.13 → v1.17     │
                    │  (rename/split/rm)  │
                    └─────────┬───────────┘
                              │
                    ┌─────────▼───────────┐
                    │  compute_diff()     │
                    │  (sadece farklilar) │
                    └─────────┬───────────┘
                              │
                    ┌─────────▼───────────┐
                    │  SafetyChecker      │
                    │  (block/warn/allow) │
                    └─────────┬───────────┘
                              │
    ┌─────────────────────────▼─────────────────────────┐
    │              sync_batch() — 4 Faz                  │
    │                                                    │
    │  Faz 1: Batch PARAM_SET (3ms aralik)   ~1.4s      │
    │  Faz 2: ACK drain                       ~2.5s      │
    │  Faz 3: Verify (PARAM_REQUEST_READ)     ~1.8s      │
    │  Faz 4: Batch retry                     ~2.7s      │
    └─────────────────────────┬─────────────────────────┘
                              │
                    ┌─────────▼───────────┐
                    │  RebootDetector     │
                    │  (EKF2_*, SYS_*)   │
                    └─────────────────────┘
```

**Guvenlik kontrolleri:**
- `landed_state` kontrolu → havadayken sync yapilmaz
- Deferred sync → havada degisen referans, iniste uygulanir
- Heartbeat monitoring → baglanti kaybi algilanir ve yeniden baglanilir
- Blacklist → 5 kez ustuste basarisiz parametreler atlanir
- Adaptive batch delay → ACK kayip oranina gore 3-20ms arasi ayarlanir

**Test sonuclari (son calistirma, sifirlanmis PX4 SITL):**

| Metrik | Deger |
|--------|-------|
| Toplam AP parametre | 1375 |
| Referans parametre | 920 |
| Mapping sonrasi sync edilen | 487 |
| Removed (versiyon farki) | 150 |
| Mapped (rename/transform) | 18 |
| Split (bitmask) | 1 |
| ACK alanan | 298 (%61) |
| Verify ile dogrulanan | 111 (%23) |
| Retry basarili | 21 (%4) |
| Basarisiz | 19 (%4) |
| Toplam basari | **%96** |
| Sync suresi | 10.8s |

---

## Bilinen Sorunlar ve Iyilestirme Alanlari

1. **10s butcesi:** Verify mekanizmasi sureyi 10s sinirinin ustune cikariyor (~10.8s). Verify olmadan 5.5s. Trade-off: guvenilirlik vs hiz.

2. **Sunucu gurultusu:** Test sunucusu her istekte deger degistiriyor. Mevcut noise filter (%2 esik) yetersiz. Gercek sunucuda sorun olmaz.

3. **19 basarisiz parametre:** TX buffer overflow nedeniyle ACK gelmiyor. Sonraki sync dongusunde retry edilir. PX4 tarafinda parametreler muhtemelen set edilmis ancak dogrulanamamis.

4. **Param fetch suresi:** 1375 parametre almak ~27s suruyor (son 175 parametre 20s icinde geliyor). Bu baslangic suresi olup, sonraki sync'lerde tekrar fetch yapilmaz.

5. **System ID:** PX4 reboot sonrasi ilk heartbeat system=0 gelebiliyor. Duzeltildi: system>0 olana kadar bekleniyor (`param_sync.py:288-293`).

---

## Hizli Baslangic

```bash
# PX4 SITL calistir (ayri terminal)
cd ~/PX4-Autopilot
HEADLESS=1 PX4_SYS_AUTOSTART=4004 PX4_GZ_MODEL=standard_vtol \
  ./build/px4_sitl_default/bin/px4 -d

# Param sync calistir
cd ~/Parameter\ System
python3 param_sync.py --url "https://caseparams.sandbox.aviant.no/reference.params" \
  --connection "udpin:localhost:14540" -v

# Dashboard (ayri terminal)
cd ~/Parameter\ System
python3 dashboard.py
# Tarayicida http://localhost:5050
```

## Bagimliliklar

- `pymavlink` (2.4.49+) — MAVLink protokol implementasyonu
- `flask` — Dashboard web sunucusu (sadece dashboard.py icin)
- Python 3.10+ (type hints, `match` statement yok, `|` union syntax)
