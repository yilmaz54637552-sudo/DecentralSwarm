flowchart TD
    %% Başlangıç ve Kurulum
    Start([Başlat]) --> Boot[BOOT: Donanım ve Telemetri Başlatma]
    Boot --> Takeoff[TAKEOFF: VTOL Modunda İrtifaya Tırmanma]
    Takeoff --> Cruise[CRUISE_FORWARD: Seyir İrtifasında Düz Uçuş]
    
    %% Görev Tetikleme
    Cruise --> CheckArm{K Tuşuna Basıldı mı?}
    CheckArm -- Hayır --> Cruise
    CheckArm -- Evet --> Turn[TURN_TO_TARGET: Hedefe Yönel / GUIDED]
    
    %% Yönelim ve Yaklaşma
    Turn --> CheckHeading{Açı Tolerans İçinde ve 1.5 sn Kararlı mı?}
    CheckHeading -- Hayır --> Turn
    CheckHeading -- Evet --> Approach[FW_APPROACH: Hedefe Yaklaşma / GUIDED]
    
    %% Dalış Kapısı Kontrolü
    Approach --> CheckDiveGate{Hedefe Mesafe <= Tetikleme Mesafesi?}
    CheckDiveGate -- Hayır --> Approach
    CheckDiveGate -- Evet --> SwitchFBWA[Sabit Kanat Moduna Geçiş: FBWA]
    
    %% Dalış Aşaması
    SwitchFBWA --> Dive[FW_DIVE: Süzülüş Hattı Takibi & QR Tarama]
    
    %% Dalış İçi Kontroller
    Dive --> CheckQR{QR Kod Çözüldü mü?}
    CheckQR -- Evet --> LogSuccess[QR Başarılı: Görselleri Kaydet]
    LogSuccess --> Pullup
    
    CheckQR -- Hayır --> CheckAlt{İrtifa <= Kurtarma İrtifası?}
    CheckAlt -- Evet --> LogAltAbort[Kurtarma İrtifası Sınırı: Çakılmayı Önle]
    LogAltAbort --> Pullup
    
    CheckAlt -- Hayır --> CheckPassed{Hedef Aşıldı / Iskaladı mı?}
    CheckPassed -- Evet --> LogPassedAbort[Hedef Aşıldı: Görevi Kes]
    LogPassedAbort --> Pullup
    
    CheckPassed -- Hayır --> CheckTimeout{Zaman Aşımı / Hata?}
    CheckTimeout -- Evet --> Pullup
    CheckTimeout -- Hayır --> Dive

    %% Tırmanış ve Döngü Sonu
    Pullup[PULLUP: VTOL Moduna Geç & Seyir İrtifasına Tırman] --> CheckRecovered{İrtifa >= Hedef İrtifa?}
    CheckRecovered -- Hayır --> Pullup
    CheckRecovered -- Evet --> Cruise