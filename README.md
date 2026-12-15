# Dağıtık (P2P) Çoklu İHA Sürü Formasyon Kontrol Sistemi

![Python](https://img.shields.io/badge/Python-3.x-3776AB?logo=python&logoColor=white)
![ZeroMQ](https://img.shields.io/badge/Messaging-ZeroMQ%20PUB%2FSUB-DF0000?logo=zeromq&logoColor=white)
![DroneKit](https://img.shields.io/badge/Autopilot-DroneKit--Python-blue)
![PyMAVLink](https://img.shields.io/badge/Protocol-MAVLink%20%2386-informational)
![ArduPilot](https://img.shields.io/badge/Simulator-ArduPilot%20SITL-E87722)
![NumPy](https://img.shields.io/badge/Math-NumPy%20%2F%20SciPy-013243?logo=numpy&logoColor=white)

Bu proje, merkezi bir yer istasyonu veya lider-takipçi (leader-follower) bağımlılığı olmadan çalışan **dağıtık (peer-to-peer) 4 İHA sürü formasyon uçuş yazılımıdır**. Her İHA; **ZeroMQ** tam bağlı (full-mesh) ağı üzerinden konum ve durum bilgisini yayınlar, bariyer senkronizasyonlu bir sonlu durum makinesi (FSM) ile eşzamanlı kalkış yapar ve **Hungarian ataması + Laplacian tabanlı konsensüs (consensus)** kullanarak dinamik olarak **Kare (0°)** ve **Baklava Dilimi (45°)** formasyonları arasında geçiş gerçekleştirir.

---

## Temel Özellikler

* **Merkeziyetsiz Full-Mesh Haberleşme:** 4 İHA, ZeroMQ `PUB/SUB` soketleri üzerinden birbirine doğrudan bağlıdır ve saniyede 2 kez (2 Hz) JSON durum/GPS paketi paylaşır.
* **Bariyer Senkronizasyonlu FSM:** Yarış durumlarını (race condition) önlemek için kademeli durum seviyeleri (`STATE_LEVELS`) kullanılır; tüm sürü `ARMED` olmadan kalkışa, tüm sürü `AIRBORNE` olmadan formasyon görevine geçilmez.
* **Dinamik Graf ve Bağlantılılık Analizi:** Aktif düğümler üzerinden Laplacian matrisi (`L = D - A`) ve ikinci en küçük özdeğer olan **Fiedler değeri** sürekli hesaplanarak ağın kopup kopmadığı izlenir.
* **Saat Senkronize Formasyon Geçişi:** Ortak sistem saati modülasyonu (`int(time.time() // 10) % 2`) ile tüm düğümler her **10 saniyede bir** ek bir koordinasyon mesajına gerek kalmadan `0°` (Kare) ve `45°` (Baklava Dilimi) arasında geçiş yapar.
* **Otomatik Şekil Uyarlaması (`auto`):** Ağdaki aktif İHA sayısına göre formasyon şablonu otomatik seçilir (4: Kare, 3: Üçgen, 2: Çizgi, diğer: V).
* **Hungarian + Salınımsız Laplacian Consensus:** Toplam uçuş mesafesini en aza indiren hedef eşleştirmesinin ardından, ölü bölge (**deadband: 0.5 m**) ve sınırlandırma (**clamping: 0.4 m**) korumalı orantısal konsensüs düzeltmesi uygulanır.
* **Heartbeat ve Failsafe (RTL):** 3.0 saniye boyunca sinyal alınamayan düğümler sürüden düşürülür; uçuş sırasında ağda tek kalma veya kritik batarya (`%15 altı`) durumunda araç otomatik olarak **RTL** (eve dönüş) moduna geçer.

---

## Sistem Mimarisi ve Ağ Topolojisi

Her İHA düğümü, eşzamanlı erişime karşı korumalı (`threading.Lock`) ortak bir `activeDrones` sözlüğü etrafında **4 arka plan iş parçacığı (daemon thread)** ve 1 ana durum raporlama döngüsü ile çalışır.

```mermaid
flowchart LR
    subgraph MESH["ZeroMQ Tam Bağlı (Full-Mesh) P2P Ağ"]
        D1["İHA 1<br/>PUB: 5555"]
        D2["İHA 2<br/>PUB: 5556"]
        D3["İHA 3<br/>PUB: 5557"]
        D4["İHA 4<br/>PUB: 5558"]
        D1 <--> D2
        D1 <--> D3
        D1 <--> D4
        D2 <--> D3
        D2 <--> D4
        D3 <--> D4
    end

    subgraph NODE["Tek İHA Düğümü (Drone Sınıfı)"]
        PUB["publish (2 Hz)<br/>GPS ve Durum Yayını"]
        SUB["subscribe<br/>Komşu Verisi Dinleme"]
        HB["heartbeat_watcher (1 Hz)<br/>Timeout ve Failsafe"]
        FSM["mission_controller<br/>FSM ve 2 Hz Görev Döngüsü"]
        MAIN["Ana Thread (0.5 Hz)<br/>print_status"]
        MEM[("activeDrones<br/>threading.Lock")]

        PUB <--> MEM
        SUB --> MEM
        HB <--> MEM
        FSM <--> MEM
        MAIN --> MEM
    end

    PUB -->|"JSON / TCP"| MESH
    MESH -->|"JSON / TCP"| SUB
    FSM -->|"MAVLink #86 / DroneKit"| AP["ArduPilot SITL<br/>TCP 8100-8400"]
```

### Düğüm ve Port Haritası (`NODES`)

| İHA ID | ArduPilot SITL Bağlantısı | ZeroMQ PUB Portu | ZeroMQ SUB Portları |
| :---: | :--- | :---: | :--- |
| `1` | `tcp:127.0.0.1:8100` | `5555` | `5556, 5557, 5558` |
| `2` | `tcp:127.0.0.1:8200` | `5556` | `5555, 5557, 5558` |
| `3` | `tcp:127.0.0.1:8300` | `5557` | `5555, 5556, 5558` |
| `4` | `tcp:127.0.0.1:8400` | `5558` | `5555, 5556, 5557` |

### Paylaşılan JSON Mesaj Formatı (2 Hz)

```json
{
  "id": "1",
  "lat": 40.765432,
  "lon": 30.391234,
  "alt": 15.0,
  "state": "MISSION",
  "state_level": 5
}
```

---

## Görev Durum Makinesi (FSM) ve Bariyer Senkronizasyonu

Bariyer kontrolleri doğrudan metin eşitliği yerine `state_level >= hedef_seviye` karşılaştırmasıyla yapılır; böylece bir İHA'nın diğerinden bir adım öne geçip `TAKEOFF` veya `MISSION` durumuna atlaması diğerlerini kilitlemez.

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> WAITING_SWARM : EKF ve GPS hazır (is_armable)
    WAITING_SWARM --> ARMED : En az 4 İHA hazır (GUIDED ve ARM)
    ARMED --> TAKEOFF : Bariyer (Tümü ARMED ve en az 4 İHA)
    TAKEOFF --> AIRBORNE : İrtifa 14.25 m üstü (%95)
    AIRBORNE --> MISSION : Bariyer (Tümü AIRBORNE)
    AIRBORNE --> RTL : Failsafe (Tek kalma veya Batarya %15 altı)
    MISSION --> RTL : Failsafe (Tek kalma veya Batarya %15 altı)
```

| Seviye | Durum (`state`) | Açıklama |
| :---: | :--- | :--- |
| `0` | `INIT` | Başlangıç durumu; otopilot bağlantısı, EKF ve GPS hazır olana kadar beklenir. |
| `1` | `WAITING_SWARM` | Hız limitleri yapılandırılır; `EXPECTED_SWARM_SIZE` kadar üye beklenir. |
| `2` | `ARMED` | Araç `GUIDED` moduna alınıp arm edilir; diğer tüm İHA'ların arm olması beklenir. |
| `3` | `TAKEOFF` | `15.0 m` hedef irtifaya eşzamanlı kalkış başlatılır (`14.25 m` eşiğine kadar izlenir). |
| `4` | `AIRBORNE` | Hedef irtifada beklenir; tüm sürünün tırmanmayı tamamlaması beklenir. |
| `5` | `MISSION` | 2 Hz dinamik formasyon, Hungarian atama ve Laplacian konsensüs döngüsü çalışır. |
| `6` | `RTL` | Failsafe tetiklenmiştir; yeni hedef gönderimi durdurulur ve araç eve döner. |

---

## Dağıtık Formasyon ve Kontrol Algoritması

`MISSION` aşamasında her İHA her **0.5 saniyede bir (2 Hz)** aşağıdaki kontrol hattını yerel olarak yürütür:

```mermaid
flowchart TD
    S["Görev Döngüsü (2 Hz)"] --> R{"Durum == RTL?"}
    R -->|"Evet"| W["2 s bekle<br/>(Hedef gönderme)"] --> S
    R -->|"Hayır"| T["Ortak Saat Modülasyonu<br/>int(time // 10) % 2"]
    T --> C{"Döngü?"}
    C -->|"0"| F0["KARE (0°)"]
    C -->|"1"| F1["BAKLAVA DİLİMİ (45°)"]
    F0 --> G["Centroid ve ENU Dönüşümü"]
    F1 --> G
    G --> L["Laplacian (L = D - A) ve<br/>Fiedler Değeri Kontrolü"]
    L --> P["Formasyon Şablonu Üret<br/>ve 2D Rotasyon Uygula"]
    P --> H["Hungarian Ataması<br/>(En Kısa Toplam Mesafe)"]
    H --> K["Laplacian Consensus<br/>(Komşu Sapmasına Göre Düzeltme)"]
    K --> DB{"Hedefe 0.5 m'den yakın mı?"}
    DB -->|"Evet"| Z["Düzeltme = (0, 0)<br/>Ölü Bölge (Deadband)"]
    DB -->|"Hayır"| CL["Düzeltmeyi en fazla 0.4 m yap<br/>Sınırlandırma (Clamping)"]
    Z --> SUM["Nihai ENU Hedefi<br/>hedef + düzeltme"]
    CL --> SUM
    SUM --> GPS["ENU → Global GPS<br/>(Centroid Referanslı)"]
    GPS --> MAV["PyMAVLink #86 Gönder<br/>(SET_POSITION_TARGET_GLOBAL_INT)"]
    MAV --> S
```

### Matematiksel Temeller

#### 1. Centroid (Sürü Merkezi) ve ENU Dönüşümü
Aktif İHA'ların enlem, boylam ve irtifa ortalaması anlık sürü merkezi (centroid) kabul edilir. Ardından GPS koordinatları, düz dünya (flat-earth) yaklaşımıyla metre cinsinden yerel **Doğu-Kuzey-Yukarı (ENU)** eksenine çevrilir *(kodda `ref_lat` radyana dönüştürülür)*:

```text
Kuzey  (North) = (lat - ref_lat) * 111139.0
Doğu   (East)  = (lon - ref_lon) * 111320.0 * cos(ref_lat)
Yukarı (Up)    = alt - ref_alt
```

#### 2. Laplacian Matrisi ve Bağlantılılık Kontrolü
Ağdaki tüm aktif İHA'lar birbirine bağlı olduğu için komşuluk matrisi (`A`), köşegeni `0` ve diğer tüm elemanları `1` olan bir matristir. Her düğümün bağlantı sayısını tutan derece matrisinden (`D`) bu matris çıkarılarak Laplacian matrisi hesaplanır:

```text
L = D - A
```

`L` matrisinin küçükten büyüğe sıralanmış özdeğerlerinden ikincisi **Fiedler değeri** olarak adlandırılır. Bu değer `0.0001`'den büyük olduğu sürece ağın kopuk olmadığı ve sürünün uzlaşıma (consensus) yakınsayabileceği doğrulanır.

#### 3. Parametrik Şablonlar ve 2D Rotasyon
Aktif İHA sayısına göre oluşturulan temel formasyon noktaları, hedef açı (`formation_heading`) kadar döndürülür:

```text
x_yeni = x * cos(açı) - y * sin(açı)
y_yeni = x * sin(açı) + y * cos(açı)
```

| `formation_type` | Otomatik Seçim (`auto`) | Geometri (`s = 5.0 m`) |
| :--- | :---: | :--- |
| `square` | 4 İHA | Kenar uzunluğu `s` olan kare (merkezden `±2.5 m`) |
| `triangle` | 3 İHA | Yarıçapı `s / √3` (~`2.89 m`) olan eşkenar üçgen (`90°`, `210°`, `330°`) |
| `line` | 2 İHA | X ekseni üzerinde merkezlenmiş düz çizgi |
| `v` | Diğer sayılar | Lider önde, yanlarda `0.7 * s` adımlı V dizilimi |
| *(Yedek)* | Uyumsuz manuel tip | Yarıçapı `0.8 * s` olan çember dizilimi |

#### 4. Hungarian Ataması
Mevcut İHA konumları ile hedef formasyon noktaları arasındaki düz çizgi (Öklid) mesafelerinden bir maliyet matrisi oluşturulur. `scipy.optimize.linear_sum_assignment` fonksiyonu kullanılarak **tüm sürünün kat edeceği toplam mesafeyi en aza indiren** birebir eşleştirme seçilir.

#### 5. Laplacian Consensus (Birikimsiz / P-Kontrol)
Her İHA, kendi konumundan atanmış formasyon ofsetini çıkararak kendi "sanal merkez algısını" hesaplar. Ardından komşularının sapmasıyla karşılaştırıp orantısal (`kc = 0.05`) bir anlık düzeltme üretir; böylece sürü dağılmadan birlikte hareket eder:

```text
sanal_merkez = kendi_konumu - hedef_ofseti
duzeltme     = -kc * (L_satiri · tum_sanal_merkezler)
```

* **Ölü Bölge (Deadband):** İHA kendi hedefine `0.5 m`'den daha yakınsa titremeyi önlemek için düzeltme `(0, 0)` yapılır.
* **Sınırlandırma (Clamping):** Hesaplanan düzeltme büyüklüğü `0.4 m`'yi aşarsa vektör `0.4 m` ile sınırlandırılır.

#### 6. MAVLink Hedef Komutu
Nihai ENU hedefi (`hedef + düzeltme`) tekrar GPS'e çevrilip `SET_POSITION_TARGET_GLOBAL_INT` (**#86**) mesajıyla (`MAV_FRAME_GLOBAL_RELATIVE_ALT_INT`) gönderilir. Kullanılan `type_mask = 0b0000111111111000` yalnızca konum alanlarını (`lat`, `lon`, `alt`) etkinleştirir; hız, ivme ve yaw alanlarını yok sayar.

---

## Önemli Yapılandırma Parametreleri

| Parametre | Varsayılan Değer | Açıklama |
| :--- | :---: | :--- |
| `EXPECTED_SWARM_SIZE` | `4` | Kalkış bariyerinin açılması için gereken İHA sayısı |
| `TARGET_ALTITUDE` | `15.0 m` | Görev uçuş irtifası (kalkış tamamlanma eşiği `%95`) |
| `formation_spacing` | `5.0 m` | Formasyon içi İHA'lar arası referans aralık (`s`) |
| `target_speed_mps` | `1.5 m/s` | Hedef yer hızı (`groundspeed`) |
| `WPNAV_ACCEL` | `100 cm/s²` | Yatay ivmelenme limiti (`1.0 m/s²`) |
| `consensus_gain` | `0.05` | Laplacian konsensüs orantısal kazancı (`kc`) |
| `consensus_max_corr` | `0.4 m` | Maksimum konsensüs düzeltme büyüklüğü (clamping) |
| `heartbeat_timeout` | `3.0 s` | Yanıt vermeyen düğümü sürüden çıkarma süresi |

---

## Gereksinimler ve Kurulum

```bash
pip install pyzmq numpy scipy dronekit pymavlink
```

Çalıştırmadan önce **ArduPilot SITL** üzerinde 4 adet araç örneğinin `tcp:127.0.0.1:8100` – `8400` portlarında aktif olması gerekir.

---

## Kullanım

*(Dosya adını kendi script adına göre değiştir.)*

### 1. Ayrı Terminallerde Çalıştırma (Önerilen)

Her İHA'nın loglarını ve durum tablosunu ayrı izlemek için 4 farklı terminalde çalıştır:

```bash
python3 swarm.py 1
python3 swarm.py 2
python3 swarm.py 3
python3 swarm.py 4
```

### 2. Tek Süreçte Tüm Sürüyü Başlatma

```bash
python3 swarm.py
```

---

## Bilinen Sınırlamalar ve Geliştirme Notları

* **`WPNAV_SPEED` Ayarı:** `configure_speed_limits()` içinde `WPNAV_SPEED` parametresi `0` olarak bırakılmıştır (`speed_cms` yorum satırındadır). Gerçek uçuş veya farklı SITL sürümlerinde beklenmedik hız kısıtlaması yaşamamak için `speed_cms` ile güncellenmelidir.
* **Dinamik Centroid Kayması:** Sürü merkezi her 0.5 saniyede anlık konumların ortalamasından yeniden hesaplandığı için rüzgar, asimetrik hareket veya gecikme durumunda formasyon zamanla yavaşça sürüklenebilir; sabit bir referans waypoint veya yavaş güncellenen sanal lider ile bu etki giderilebilir.
* **RTL Düğümünün Merkez Hesabına Etkisi:** Düşük batarya nedeniyle `RTL` moduna geçen bir İHA yayın yapmaya devam ettiği için 3 saniyelik timeout'a düşene kadar diğer İHA'ların centroid ve Hungarian hesaplamasına dahil olur. Hesaplamalarda `state != "RTL"` filtresi uygulanması önerilir.
* **Sık Hungarian Yeniden Ataması:** 45° gibi simetrik dönüşlerde maliyetler birbirine çok yakın olduğundan, her 0.5 saniyede bir eşleme yapmak asenkron ağ gecikmelerinde düğümler arasında geçici hedef değişimlerine yol açabilir; atamanın yalnızca formasyon/düğüm sayısı değiştiğinde tetiklenmesi ve çarpışma önleme (collision avoidance) katmanı eklenmesi planlanabilir.
* **Saat Senkronizasyonu:** Farklı bilgisayarlarda (ör. 4 ayrı görev bilgisayarı) çalıştırılacaksa eşzamanlı 10 saniyelik geçişler için sistem saatlerinin NTP veya GPS zamanı ile senkronize olması gerekir.
