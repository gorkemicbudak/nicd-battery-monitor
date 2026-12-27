"""
Ni-Cd Pil ve Ortam İzleme Sistemi - PC Sunucusu
- STM32'den gelen "$NICD,...*CS" satırlarını okur (USB CDC veya RS485).
- XOR checksum ve sıra numarası (seq) doğrulaması yapar; bozuk veriyi çöpe atar.
- Her saniyeyi otomatik olarak pc-app/kayitlar/ altına CSV dosyasına yazar.
- http://localhost:5000 adresinde canlı web arayüzünü yayınlar.
- Donanım olmadan test için "--demo" simülatör modunu destekler.
"""

from __future__ import annotations

import argparse                   # Komut satırı parametreleri (--port, --baud, --demo) için
import csv                        # Ölçümleri Excel uyumlu CSV dosyasına yazmak için
import logging                    # Flask'ın gereksiz konsol yazılarını susturmak için
import math                       # Demo modunda yumuşak sıcaklık/voltaj dalgalanması için
import random                     # Demo modunda gerçekçi sensör gürültüsü üretmek için
import threading                  # Seri port okumayı web sunucusundan ayrı kolda (thread) yürütmek için
import time                       # Bağlantı kopma süresi (> 3 sn) ve 1 Hz zamanlama için
from collections import deque   # Son 120 saniyenin grafik geçmişini sabit bellekte tutmak için
from datetime import datetime     # CSV dosya adı ve zaman damgası için
from pathlib import Path          # Dosya yollarını Windows'ta güvenli oluşturmak için

import serial                     # pyserial: USB CDC / USB-RS485 COM port okumak için
from serial.tools import list_ports  # Bağlı COM portlarını listelemek için
from flask import Flask, jsonify, render_template, request, send_file  # Yerel web sunucusu ve dosya indirme için 


# =============================================================================
# 1. PROTOKOL TANIMLARI (STM32 telemetry.h ile BİREBİR AYNI!)
# =============================================================================

# Bit maskesi -> (Kısa Kod, Türkçe Açıklama, Önem Seviyesi)
FLAG_DEFS: list[tuple[int, str, str, str]] = [
    (1 << 5, "SMOKE_ALARM",    "DUMAN / GAZ ALARMI!",                   "critical"),
    (1 << 9, "ADC_ERR",        "STM32 Dahili ADC Donanım Hatası",       "error"),
    (1 << 1, "ADS_ERR",        "ADS1115 I2C İletişim Hatası",           "error"),
    (1 << 0, "CELL_FAULT",     "Hücre Yok / Temassız / Aralık Dışı",    "error"),
    (1 << 6, "CELL_LOW",       "Hücre Gerilimi Kritik Düşük (< 1.00 V)","error"),
    (1 << 7, "CELL_HIGH",      "Hücre Gerilimi Yüksek (> 1.60 V)",      "warn"),
    (1 << 8, "CELL_IMBALANCE", "Hücre Dengesizliği (> 50 mV)",          "warn"),
    (1 << 2, "BME_ERR",        "BME280 Sensörü Yok / Hatalı",           "warn"),
    (1 << 4, "MQ2_ERR",        "MQ-2 Duman Sensörü Yok / Hatalı",       "warn"),
    (1 << 3, "MQ2_WARMUP",     "MQ-2 Duman Sensörü Isınıyor (120 s)",   "info"),
]

CONNECTION_TIMEOUT_SEC = 3.0  # 3 saniyeden uzun veri gelmezse "BAĞLANTI YOK" say


def calc_checksum(payload: str) -> int:
    """'$' ile '*' arasındaki metnin XOR checksum değerini hesaplar (telemetry.c ile aynı)."""
    cs = 0
    for ch in payload:
        cs ^= ord(ch)  # Her karakterin ASCII kodunu sırayla XOR işlemine sok
    return cs & 0xFF   # Sonucu 1 bayt (0x00..0xFF) aralığında tut


def parse_opt_int(text: str) -> int | None:
    """Boş sütunu None, dolu sütunu tamsayıya çevirir (boş sütun asla sahte 0 olmaz!)."""
    s = text.strip()
    return None if s == "" else int(s)


def parse_opt_float(text: str) -> float | None:
    """Boş sütunu None, dolu sütunu ondalıklı sayıya çevirir."""
    s = text.strip()
    return None if s == "" else float(s)


def fmt_tr_num(value: float | None, decimals: int) -> str:
    """Ondalıklı sayıyı Türkçe Excel uyumlu virgüllü metne çevirir (ör. 1.252 -> '1,252')."""
    if value is None:
        return ""
    return f"{value:.{decimals}f}".replace(".", ",")


def fmt_uptime_hms(sec: int) -> str:
    """Saniye cinsinden çalışma süresini 'SS:DD:sn' biçimine çevirir."""
    h = sec // 3600
    m = (sec % 3600) // 60
    s = sec % 60
    return f"{h:02d}:{m:02d}:{s:02d}"


def decode_flags(flags: int) -> list[dict[str, str]]:
    """16-bit hex bayrak sayısını (ör. 0x0014) okunabilir Türkçe alarm listesine çevirir."""
    active: list[dict[str, str]] = []
    for mask, code, label, level in FLAG_DEFS:
        if flags & mask:  # İlgili bit 1 ise o uyarı aktiftir
            active.append({"code": code, "label": label, "level": level})
    return active


def parse_nicd_frame(line: str) -> dict | None:
    """
    Tek bir "$NICD,...*CS" satırını doğrular ve sözlüğe (dict) ayrıştırır.
    Checksum tutmazsa veya biçim bozuksa None döner (bozuk veri asla ekrana yansımaz).
    """
    line = line.strip()
    if not line.startswith("$NICD,") or "*" not in line:
        return None

    star_idx = line.rfind("*")
    payload = line[1:star_idx]       # '$' hariç, '*' öncesi tüm veri
    cs_text = line[star_idx + 1:]    # '*' sonrası 2 haneli hex checksum

    # Checksum uzunluğu tam 2 karakter olmalı ve hesaplanan değerle birebir eşleşmeli
    if len(cs_text) != 2:
        return None
    try:
        rx_cs = int(cs_text, 16)
    except ValueError:
        return None

    if calc_checksum(payload) != rx_cs:
        return None  # Hat paraziti / veri bozulması tespit edildi!

    parts = payload.split(",")
    # Standart NICD v1 çerçevesi her zaman tam 21 sütundur (NICD + 20 alan)
    if len(parts) != 21 or parts[0] != "NICD":
        return None

    try:
        seq = int(parts[1])
        uptime_s = int(parts[2])
        cell_count = int(parts[3])
        cells_mv = [parse_opt_int(parts[4 + i]) for i in range(10)]  # c1..c10
        pack_mv = parse_opt_int(parts[14])
        vdda_mv = parse_opt_int(parts[15])
        temp_c = parse_opt_float(parts[16])
        rh_pct = parse_opt_float(parts[17])
        press_hpa = parse_opt_float(parts[18])
        smoke_ratio = parse_opt_float(parts[19])
        flags = int(parts[20], 16)
    except ValueError:
        return None

    # Geçerli hücreler üzerinden en düşük, en yüksek ve dengesizlik (max - min) hesabı
    valid_cells = [(i + 1, mv) for i, mv in enumerate(cells_mv[:cell_count]) if mv is not None]
    if valid_cells:
        min_idx, min_mv = min(valid_cells, key=lambda x: x[1])
        max_idx, max_mv = max(valid_cells, key=lambda x: x[1])
        imbalance_mv = max_mv - min_mv
    else:
        min_idx = max_idx = None
        min_mv = max_mv = imbalance_mv = None

    return {
        "seq": seq,
        "uptime_s": uptime_s,
        "cell_count": cell_count,
        "cells_mv": cells_mv,
        "pack_mv": pack_mv,
        "vdda_mv": vdda_mv,
        "temp_c": temp_c,
        "rh_pct": rh_pct,
        "press_hpa": press_hpa,
        "smoke_ratio": smoke_ratio,
        "flags": flags,
        "flags_hex": f"{flags:04X}",
        "alarms": decode_flags(flags),
        "min_cell_mv": min_mv,
        "min_cell_idx": min_idx,
        "max_cell_mv": max_mv,
        "max_cell_idx": max_idx,
        "imbalance_mv": imbalance_mv,
        "raw": line,
    }


# =============================================================================
# 2. PAYLAŞILAN DURUM YÖNETİCİSİ + OTOMATİK CSV KAYITÇI
# =============================================================================

class TelemetryState:
    """Seri port okuma kolu ile Flask web sunucusu arasında güvenli veri paylaşım deposu."""

    def __init__(self, mode: str, port_name: str, enable_csv: bool) -> None:
        self.lock = threading.Lock()            # İki iş parçacığı aynı anda veriyi bozmasın diye kilit
        self.mode = mode                        # "serial" veya "demo"
        self.port_name = port_name              # Örn. "COM4" veya "DEMO SİMÜLATÖR"
        self.port_open = (mode == "demo")       # Fiziksel COM port şu an açık mı?

        self.latest: dict | None = None         # Son gelen geçerli ölçüm paketi
        self.last_rx_mono: float | None = None  # Son paketin geldiği an (monotonic saat)
        self.last_rx_clock: str = "--:--:--"    # Ekranda gösterilecek saat (HH:MM:SS)

        self.rx_ok = 0                          # Doğru checksum ile alınan toplam paket
        self.rx_bad = 0                         # Checksum/biçim hatası nedeniyle çöpe atılan paket
        self.rx_lost = 0                        # Sıra numarası (seq) atlamasından yakalanan kayıp paket
        self.rx_restarts = 0                    # STM32 yeniden başlama sayısı (çalışma süresi geriye düştü: IWDG, güç, NRST)
        self.last_seq: int | None = None
        self.last_uptime: int | None = None
        self.last_error: str = ""

        # Canlı veri hızı (Hz) hesabı için son 15 paketin geliş zamanları
        self.rx_times: deque[float] = deque(maxlen=15)

        # Çoklu sensör grafiği için son 300 saniyenin (5 dakika) özet geçmişi
        self.history: deque[dict] = deque(maxlen=300)

        # Saat damgalı Canlı Olay ve Alarm Günlüğü (en yeni üstte, son 50 olay)
        self.events: deque[dict] = deque(maxlen=50)
        self._prev_flags: int | None = None     # Alarm başlangıç/bitiş geçişlerini yakalamak için
        self._was_connected: bool = False       # Bağlantı kopma/gelme geçişini yakalamak için

        # Demo modunda web arayüzünden değiştirilebilen test senaryosu
        self.demo_scenario = "normal"           # normal | 1s | smoke | low_cell | disconnect
        self.inject_bad_once = False            # True yapılınca tek seferlik bozuk paket gönderilir

        # Oturum boyunca (şu ana kadar) ölçülen kümülatif hücre gerilimi istatistikleri
        self.cell_max_mv: int | None = None
        self.cell_max_idx: int | None = None
        self.cell_max_time: str = ""
        self.cell_min_mv: int | None = None
        self.cell_min_idx: int | None = None
        self.cell_min_time: str = ""
        self.cell_sum_mv: int = 0
        self.cell_sample_count: int = 0
        self.cell_packet_count: int = 0

        # CSV dosyasını başlat (varsayılan açık)
        self.csv_path: Path | None = None
        self._csv_file = None
        self._csv_writer = None
        if enable_csv:
            self._open_csv()

        self._log_event("info", f"İzleme başlatıldı ({port_name})")

    def reset_cell_stats(self) -> None:
        """Şu ana kadar toplanan oturum hücre Min/Ort/Max istatistiklerini sıfırlar."""
        with self.lock:
            self.cell_max_mv = None
            self.cell_max_idx = None
            self.cell_max_time = ""
            self.cell_min_mv = None
            self.cell_min_idx = None
            self.cell_min_time = ""
            self.cell_sum_mv = 0
            self.cell_sample_count = 0
            self.cell_packet_count = 0
            self._log_event("info", "Hücre oturum istatistikleri (Min/Ort/Max) sıfırlandı")

    def _log_event(self, level: str, msg: str, clock_str: str | None = None) -> None:
        """Olay günlüğünün en üstüne saat damgalı yeni bir kayıt ekler (kilit içeriden tutulmalı)."""
        t_str = clock_str or datetime.now().strftime("%H:%M:%S")
        self.events.appendleft({"time": t_str, "level": level, "msg": msg})

    def _open_csv(self) -> None:
        """pc-app/kayitlar/ altında Türkçe Excel uyumlu (UTF-8 BOM + ';') CSV dosyası açar."""
        log_dir = Path(__file__).resolve().parent / "kayitlar"
        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = log_dir / f"nicd_{stamp}.csv"
        # utf-8-sig + delimiter=';': Türkçe Windows Excel'de çift tıklandığında sütunlar ve
        # Türkçe karakterler bozulmadan, tüm sayılar gerçek sayı biçiminde açılır.
        self._csv_file = open(self.csv_path, "w", newline="", encoding="utf-8-sig")
        self._csv_writer = csv.writer(self._csv_file, delimiter=";")
        self._csv_writer.writerow([
            "Tarih",
            "Saat",
            "Paket No",
            "Çalışma Süresi",
            "Aktif Hücre Sayısı",
            "Hücre 1 (V)", "Hücre 2 (V)", "Hücre 3 (V)", "Hücre 4 (V)", "Hücre 5 (V)",
            "Hücre 6 (V)", "Hücre 7 (V)", "Hücre 8 (V)", "Hücre 9 (V)", "Hücre 10 (V)",
            "Paket Toplam (V)",
            "Min Hücre (V)",
            "Ort Hücre (V)",
            "Max Hücre (V)",
            "Hücre Farkı ΔV (mV)",
            "Sıcaklık (°C)",
            "Bağıl Nem (%)",
            "Basınç (hPa)",
            "Duman (Rs/R0)",
            "Duman Durumu",
            "MCU Besleme VDDA (V)",
            "Sistem Durumu",
            "Geçerli Paket",
            "Kayıp Paket",
            "Bozuk Paket",
            "Yeniden Başlama",
        ])
        self._csv_file.flush()
        print(f"[CSV] Kayıt dosyası açıldı: {self.csv_path}")

    def close(self) -> None:
        """Program kapanırken CSV dosyasını güvenle kapatır."""
        if self._csv_file is not None:
            self._csv_file.close()
            self._csv_file = None

    def handle_line(self, line: str) -> None:
        """Seri porttan veya demo üreticisinden gelen her satırı işler."""
        line = line.strip()
        if not line:
            return

        # Hat gürültüsü '$' önüne bayt eklemişse çerçevenin gerçek başlangıcına atla
        # (checksum yine denetlenir; verinin kendisi bozuksa çerçeve aşağıda reddedilir)
        start = line.find("$NICD,")
        if start > 0:
            line = line[start:]

        # "[NICD] ..." gibi insan okunabilir açılış mesajlarını hata saymadan konsola ve günlüğe yaz
        if not line.startswith("$"):
            # '$' işareti bozulmuş çerçeveyi de bozuk say (bağlanırken gelen ilk yarım satır hariç)
            if "NICD," in line and self.last_seq is not None:
                with self.lock:
                    self.rx_bad += 1
            print(f"[STM32] {line}")
            with self.lock:
                self._log_event("info", f"STM32: {line[:80]}")
            return

        parsed = parse_nicd_frame(line)
        now_mono = time.monotonic()
        now_dt = datetime.now()
        clock_str = now_dt.strftime("%H:%M:%S")

        with self.lock:
            if parsed is None:
                # '$' ile başlayan ama checksum/formatı bozuk satır: çöpe at ve hem sayacı hem günlüğü güncelle!
                self.rx_bad += 1
                self.last_error = f"Bozuk çerçeve reddedildi ({clock_str})"
                self._log_event("warn", f"Bozuk paket çöpe atıldı (#{self.rx_bad} checksum/format hatası)", clock_str)
                print(f"[UYARI] Bozuk çerçeve atlandı (#{self.rx_bad}): {line}")
                return

            # Bağlantı yeni kurulduysa veya kopmadan sonra geri geldiyse günlüğe işle
            if not self._was_connected:
                self._was_connected = True
                self._log_event("ok", f"Veri akışı bağlandı (Paket #{parsed['seq']})", clock_str)

            # Sıra numarası (seq) kontrolü: arada atlanan paket varsa kayıp sayacına ve günlüğe ekle
            seq = parsed["seq"]
            uptime = parsed["uptime_s"]
            if self.last_seq is not None:
                if self.last_uptime is not None and uptime < self.last_uptime:
                    self.rx_restarts += 1  # 24 saat testinde beklenmeyen sıfırlanmaların kanıtı (CSV'ye yazılır)
                    self._log_event("info", "STM32 yeniden başladı, sıra sayacı sıfırlandı", clock_str)
                    print("[BİLGİ] Cihaz yeniden başladı, sıra sayacı sıfırlandı.")
                else:
                    diff = (seq - self.last_seq) & 0xFFFF  # 65535 -> 0 dönüşünü doğru hesapla
                    if diff > 1:
                        lost = diff - 1
                        self.rx_lost += lost
                        self._log_event("warn", f"{lost} paket kaybı tespit edildi (#{self.last_seq} → #{seq})", clock_str)
                        print(f"[UYARI] {lost} paket kayıp tespit edildi (seq {self.last_seq} -> {seq})")

            # Alarm bayraklarındaki (flags) yeni başlayan veya düzelen durumları yakala
            flags = parsed["flags"]
            if self._prev_flags is None:
                # İlk pakette aktif olan uyarıları başlangıç durumu olarak kaydet
                for mask, _code, label, level in FLAG_DEFS:
                    if flags & mask:
                        ev_lvl = "crit" if level in ("critical", "error") else ("warn" if level == "warn" else "info")
                        self._log_event(ev_lvl, f"Aktif durum: {label}", clock_str)
            else:
                changed = flags ^ self._prev_flags  # Sadece değişen bitleri bul (XOR)
                if changed:
                    for mask, _code, label, level in FLAG_DEFS:
                        if changed & mask:
                            if flags & mask:
                                ev_lvl = "crit" if level in ("critical", "error") else ("warn" if level == "warn" else "info")
                                self._log_event(ev_lvl, f"ALARM / UYARI: {label}", clock_str)
                            else:
                                self._log_event("ok", f"Düzeldi: {label}", clock_str)
            self._prev_flags = flags

            self.last_seq = seq
            self.last_uptime = uptime
            self.rx_ok += 1
            self.latest = parsed
            self.last_rx_mono = now_mono
            self.last_rx_clock = clock_str
            self.rx_times.append(now_mono)
            self.last_error = ""

            # Oturum boyunca (şu ana kadar) ölçülen hücre Min / Ort / Max istatistiklerini güncelle
            valid_pairs = [
                (i + 1, mv)
                for i, mv in enumerate(parsed["cells_mv"][:parsed["cell_count"]])
                if mv is not None
            ]
            if valid_pairs:
                self.cell_packet_count += 1
                for c_idx, mv in valid_pairs:
                    self.cell_sum_mv += mv
                    self.cell_sample_count += 1
                    if self.cell_max_mv is None or mv > self.cell_max_mv:
                        self.cell_max_mv = mv
                        self.cell_max_idx = c_idx
                        self.cell_max_time = clock_str
                    if self.cell_min_mv is None or mv < self.cell_min_mv:
                        self.cell_min_mv = mv
                        self.cell_min_idx = c_idx
                        self.cell_min_time = clock_str

            # 5 sensörün tamamını (basınç dahil!) 5 dakikalık grafik geçmişine ekle
            self.history.append({
                "t": clock_str,
                "pack_v": None if parsed["pack_mv"] is None else round(parsed["pack_mv"] / 1000.0, 3),
                "temp_c": parsed["temp_c"],
                "rh_pct": parsed["rh_pct"],
                "press_hpa": parsed["press_hpa"],
                "smoke_ratio": parsed["smoke_ratio"],
            })

            # CSV dosyasına Türkçe Excel uyumlu (noktalı virgül ayraçlı, virgül ondalıklı, okunabilir) satır yaz
            if self._csv_writer is not None and self._csv_file is not None:
                avg_cell_v = (
                    (sum(mv for _, mv in valid_pairs) / len(valid_pairs)) / 1000.0
                    if valid_pairs else None
                )
                smoke_alarm = bool(flags & (1 << 5))
                smoke_warmup = bool(flags & (1 << 3))
                if smoke_alarm:
                    smoke_text = "DUMAN ALARMI!"
                elif smoke_warmup:
                    smoke_text = "Isınıyor (120 s)"
                elif parsed["smoke_ratio"] is not None:
                    smoke_text = "Temiz Hava"
                else:
                    smoke_text = "Bağlı Değil"

                status_text = (
                    "NORMAL"
                    if not parsed["alarms"]
                    else " | ".join(a["label"] for a in parsed["alarms"])
                )

                self._csv_writer.writerow([
                    now_dt.strftime("%d.%m.%Y"),
                    clock_str,
                    parsed["seq"],
                    fmt_uptime_hms(parsed["uptime_s"]),
                    parsed["cell_count"],
                    *["" if v is None else fmt_tr_num(v / 1000.0, 3) for v in parsed["cells_mv"]],
                    "" if parsed["pack_mv"] is None else fmt_tr_num(parsed["pack_mv"] / 1000.0, 3),
                    "" if parsed["min_cell_mv"] is None else fmt_tr_num(parsed["min_cell_mv"] / 1000.0, 3),
                    fmt_tr_num(avg_cell_v, 3),
                    "" if parsed["max_cell_mv"] is None else fmt_tr_num(parsed["max_cell_mv"] / 1000.0, 3),
                    "" if parsed["imbalance_mv"] is None else parsed["imbalance_mv"],
                    fmt_tr_num(parsed["temp_c"], 1),
                    fmt_tr_num(parsed["rh_pct"], 1),
                    fmt_tr_num(parsed["press_hpa"], 1),
                    fmt_tr_num(parsed["smoke_ratio"], 2),
                    smoke_text,
                    "" if parsed["vdda_mv"] is None else fmt_tr_num(parsed["vdda_mv"] / 1000.0, 3),
                    status_text,
                    self.rx_ok,
                    self.rx_lost,
                    self.rx_bad,
                    self.rx_restarts,
                ])
                self._csv_file.flush()

    def snapshot(self) -> dict:
        """Web arayüzünün /api/data isteğine döneceği güncel JSON özetini hazırlar."""
        now_mono = time.monotonic()
        with self.lock:
            if self.last_rx_mono is None:
                age_sec = None
                connected = False
            else:
                age_sec = round(now_mono - self.last_rx_mono, 1)
                connected = (age_sec <= CONNECTION_TIMEOUT_SEC)

            # Bağlantı koptuğu anda (> 3 sn) olay günlüğüne tek seferlik kritik kayıt düş
            if self._was_connected and not connected:
                self._was_connected = False
                self._log_event("crit", "Bağlantı koptu! (> 3 sn veri gelmiyor)")

            # Canlı paket hızı (Hz) hesabı
            if connected and len(self.rx_times) >= 2:
                span = self.rx_times[-1] - self.rx_times[0]
                rx_hz = round((len(self.rx_times) - 1) / span, 2) if span > 0 else 0.0
            else:
                rx_hz = 0.0

            # Oturum boyunca (şu ana kadar) ölçülen hücre gerilim istatistikleri özeti
            if self.cell_sample_count > 0 and self.cell_max_mv is not None and self.cell_min_mv is not None:
                avg_mv = round(self.cell_sum_mv / self.cell_sample_count, 1)
                diff_mv = self.cell_max_mv - self.cell_min_mv
            else:
                avg_mv = None
                diff_mv = None

            return {
                "mode": self.mode,
                "port": self.port_name,
                "port_open": self.port_open,
                "connected": connected,
                "age_sec": age_sec,
                "rx_hz": rx_hz,
                "last_rx_clock": self.last_rx_clock,
                "demo_scenario": self.demo_scenario,
                "csv_enabled": self.csv_path is not None,
                "csv_file": self.csv_path.name if self.csv_path else "Kapalı",
                "stats": {
                    "ok": self.rx_ok,
                    "bad": self.rx_bad,
                    "lost": self.rx_lost,
                    "last_error": self.last_error,
                },
                "cell_stats": {
                    "max_mv": self.cell_max_mv,
                    "max_cell": self.cell_max_idx,
                    "max_time": self.cell_max_time,
                    "min_mv": self.cell_min_mv,
                    "min_cell": self.cell_min_idx,
                    "min_time": self.cell_min_time,
                    "avg_mv": avg_mv,
                    "diff_mv": diff_mv,
                    "samples": self.cell_sample_count,
                    "packets": self.cell_packet_count,
                },
                "data": self.latest,
                "history": list(self.history),
                "events": list(self.events),
            }
# =============================================================================
# 3. ARKA PLAN OKUYUCULAR (GERÇEK SERİ PORT + DEMO SİMÜLATÖR)
# =============================================================================

def serial_reader_loop(state: TelemetryState, port: str, baud: int) -> None:
    """
    COM porttan satır satır veri okur. Kablo çekilirse program çökmez;
    1.5 saniyede bir yeniden bağlanmayı dener.
    """
    while True:
        try:
            with serial.Serial(port, baud, timeout=1.0) as ser:
                with state.lock:
                    state.port_open = True
                print(f"[BAĞLANDI] {port} @ {baud} baud dinleniyor...")
                while True:
                    raw = ser.readline()  # Satır sonu (\n) gelene veya 1 sn dolana kadar oku
                    if raw:
                        text = raw.decode("ascii", errors="replace")
                        state.handle_line(text)
        except (serial.SerialException, OSError) as exc:
            with state.lock:
                state.port_open = False
                state.last_error = f"Port erişilemiyor ({port})"
            print(f"[BAĞLANTI YOK] {port} açılamadı ({exc}). 1.5 sn sonra tekrar deneniyor...")
            time.sleep(1.5)


def build_demo_frame(seq: int, uptime: int, scenario: str) -> str:
    """Test için gerçekçi bir '$NICD,...*CS' metni üretir (aynı parser'dan geçer!)."""
    wave = math.sin(uptime / 12.0)  # Değerlerin yavaşça dalgalanması için sinüs eğrisi

    if scenario == "1s":
        # 1S senaryosu: yalnızca 1S hücre var, BME280 ve MQ-2 bağlı değil
        cell_count = 1
        c1 = int(round(1248 + 4 * wave + random.randint(-2, 2)))
        cells = [c1] + [None] * 9
        pack_mv = c1
        temp_c = rh_pct = press_hpa = smoke_ratio = None
        flags = (1 << 2) | (1 << 4)  # 0x0014: BME_ERR | MQ2_ERR
    else:
        # Tam 10S + BME280 + MQ-2 simülasyonu
        cell_count = 10
        base = [1252, 1248, 1255, 1246, 1250, 1249, 1253, 1247, 1251, 1248]
        cells = [int(round(v + 3 * wave + random.randint(-2, 2))) for v in base]
        temp_c = round(24.4 + 0.6 * wave + random.uniform(-0.1, 0.1), 1)
        rh_pct = round(47.8 + 1.5 * math.cos(uptime / 15.0), 1)
        press_hpa = round(1012.6 + 0.3 * wave, 1)
        smoke_ratio = round(0.96 + random.uniform(-0.02, 0.02), 2)
        flags = 0

        if scenario == "smoke":
            smoke_ratio = round(0.36 + random.uniform(-0.03, 0.03), 2)
            flags |= (1 << 5)  # SMOKE_ALARM (0x0020)
        elif scenario == "low_cell":
            cells[3] = int(round(945 + random.randint(-3, 3)))  # 4. hücre kritik düşük!
            flags |= (1 << 6) | (1 << 8)  # CELL_LOW | CELL_IMBALANCE

        pack_mv = sum(c for c in cells if c is not None)

    vdda_mv = 3294 + random.randint(-3, 3)

    fields = [
        "NICD", str(seq), str(uptime), str(cell_count),
        *["" if c is None else str(c) for c in cells],
        "" if pack_mv is None else str(pack_mv),
        str(vdda_mv),
        "" if temp_c is None else f"{temp_c:.1f}",
        "" if rh_pct is None else f"{rh_pct:.1f}",
        "" if press_hpa is None else f"{press_hpa:.1f}",
        "" if smoke_ratio is None else f"{smoke_ratio:.2f}",
        f"{flags:04X}",
    ]
    payload = ",".join(fields)
    cs = calc_checksum(payload)
    return f"${payload}*{cs:02X}"


def demo_generator_loop(state: TelemetryState) -> None:
    """Donanım yokken 1 Hz hızında sahte STM32 çerçeveleri üreten arka plan döngüsü."""
    seq = 0
    uptime = 0
    print("[DEMO] Simülatör başlatıldı (1 Hz). Senaryoyu web panelinden değiştirebilirsin.")
    while True:
        time.sleep(1.0)
        with state.lock:
            scenario = state.demo_scenario
            bad_once = state.inject_bad_once
            state.inject_bad_once = False

        if bad_once:
            # Checksum'ı bilerek yanlış (*FF) bir satır gönder -> bozuk paket sayacını test et!
            state.handle_line("$NICD,999,999,1,9999,,,,,,,,,,9999,3300,,,,,0000*FF")
            continue

        if scenario == "disconnect":
            # Bilerek veri göndermiyoruz ki panel 3 sn sonra "BAĞLANTI YOK" desin
            continue

        uptime += 1
        seq = (seq + 1) & 0xFFFF
        frame = build_demo_frame(seq, uptime, scenario)
        state.handle_line(frame)


# =============================================================================
# 4. FLASK WEB SUNUCUSU
# =============================================================================

app = Flask(__name__, template_folder="templates")
STATE: TelemetryState | None = None


@app.route("/")
def index():
    """Ana web paneli sayfasını (templates/index.html) gönderir."""
    return render_template("index.html")


@app.route("/api/data")
def api_data():
    """Web sayfasının her 1 saniyede bir çektiği canlı JSON ölçüm verisi."""
    assert STATE is not None
    return jsonify(STATE.snapshot())


@app.route("/api/download_csv")
def api_download_csv():
    """Aktif CSV kayıt dosyasını tek tıkla tarayıcıya (Excel uyumlu) indirir."""
    assert STATE is not None
    with STATE.lock:
        path = STATE.csv_path
        if STATE._csv_file is not None:
            STATE._csv_file.flush()  # İndirmeden hemen önce son satırların diske yazıldığından emin ol

    if path is None or not path.exists():
        return jsonify({"ok": False, "error": "Aktif CSV kayıt dosyası bulunamadı"}), 404

    return send_file(
        path,
        mimetype="text/csv; charset=utf-8",
        as_attachment=True,
        download_name=path.name,
    )


@app.route("/api/reset_cell_stats", methods=["POST"])
def api_reset_cell_stats():
    """Oturum boyunca biriken hücre Min/Ort/Max/ΔV istatistiklerini sıfırlar."""
    assert STATE is not None
    STATE.reset_cell_stats()
    return jsonify({"ok": True})


@app.route("/api/demo_scenario", methods=["POST"])
def api_demo_scenario():
    """Yalnızca --demo modunda test senaryosu değiştirmek için kullanılan uç nokta."""
    assert STATE is not None
    if STATE.mode != "demo":
        return jsonify({"ok": False, "error": "Yalnızca --demo modunda kullanılabilir"}), 400

    body = request.get_json(silent=True) or {}
    scenario = str(body.get("scenario", "")).strip()

    with STATE.lock:
        if scenario == "bad_frame":
            STATE.inject_bad_once = True
            return jsonify({"ok": True, "action": "bad_frame"})
        if scenario in {"normal", "1s", "smoke", "low_cell", "disconnect"}:
            STATE.demo_scenario = scenario
            return jsonify({"ok": True, "demo_scenario": scenario})

    return jsonify({"ok": False, "error": "Geçersiz senaryo"}), 400


# =============================================================================
# 5. PROGRAM GİRİŞ NOKTASI
# =============================================================================

def print_available_ports() -> None:
    """Bilgisayara takılı seri (COM) portlarını listeler."""
    ports = list(list_ports.comports())
    if not ports:
        print("  (Şu an bağlı COM port bulunamadı.)")
        return
    for p in ports:
        print(f"  - {p.device}: {p.description}")


def main() -> None:
    global STATE

    parser = argparse.ArgumentParser(description="Ni-Cd İzleme Sistemi PC Sunucusu")
    parser.add_argument("--port", help="STM32 USB CDC veya USB-RS485 portu (ör. COM4)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud hızı (varsayılan: 115200)")
    parser.add_argument("--demo", action="store_true", help="Donanım olmadan simülatör modunda çalıştır")
    parser.add_argument("--web-port", type=int, default=5000, help="Web arayüz portu (varsayılan: 5000)")
    parser.add_argument("--no-csv", action="store_true", help="CSV dosya kaydını kapat")
    args = parser.parse_args()

    if not args.demo and not args.port:
        print("HATA: Ya '--port COMx' ya da '--demo' belirtmelisin!\n")
        print("Mevcut COM portları:")
        print_available_ports()
        print("\nÖrnekler:")
        print("  py nicd_monitor.py --demo")
        print("  py nicd_monitor.py --port COM4")
        return

    mode = "demo" if args.demo else "serial"
    port_name = "DEMO SİMÜLATÖR" if args.demo else args.port
    STATE = TelemetryState(mode=mode, port_name=port_name, enable_csv=not args.no_csv)

    # Arka plan okuma kolunu başlat (daemon=True: Ctrl+C basınca otomatik kapanır)
    if args.demo:
        worker = threading.Thread(target=demo_generator_loop, args=(STATE,), daemon=True)
    else:
        worker = threading.Thread(target=serial_reader_loop, args=(STATE, args.port, args.baud), daemon=True)
    worker.start()

    # Flask'ın her saniye konsola "GET /api/data 200" basmasını kapat
    logging.getLogger("werkzeug").setLevel(logging.WARNING)

    print("=" * 60)
    print(f"Ni-Cd İzleme Paneli hazır!")
    print(f"Tarayıcıda aç: http://localhost:{args.web_port}")
    print(f"Kapatmak için: Ctrl + C")
    print("=" * 60)

    try:
        # use_reloader=False ÇOK ÖNEMLİ: Açık olursa Flask COM portunu 2 kez açmaya çalışıp hata verir!
        app.run(host="127.0.0.1", port=args.web_port, debug=False, use_reloader=False, threaded=True)
    finally:
        STATE.close()


if __name__ == "__main__":
    main()