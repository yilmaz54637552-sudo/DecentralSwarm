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

* **Merkeziyetsiz Full-Mesh Haberleşme:** 4 İHA, ZeroMQ `PUB/SUB` soketleri üzerinden birbirine doğrudan bağlıdır ve 2 Hz periyotla JSON durum/GPS paketi paylaşır.
* **Bariyer Senkronizasyonlu FSM:** Yarış durumlarını (race condition) önlemek için kademeli durum seviyeleri (`STATE_LEVELS`) kullanılır; tüm sürü `ARMED` olmadan kalkışa, tüm sürü `AIRBORNE` olmadan formasyon görevine geçilmez.
* **Dinamik Graf ve Bağlantılılık Analizi:** Aktif düğümler üzerinden Laplacian matrisi ($L = D - A$) ve ikinci en küçük özdeğer olan **Fiedler değeri ($\lambda_2$)** sürekli hesaplanarak ağ bağlantılılığı izlenir.
* **Saat Senkronize Formasyon Geçişi:** Ortak sistem saati modülasyonu (`int(time.time() // 10) % 2`) ile tüm düğümler her **10 saniyede bir** ek bir koordinasyon mesajına gerek kalmadan `0°` (Kare) ve `45°` (Baklava Dilimi) arasında geçiş yapar.
* **Otomatik Şekil Uyarlaması (`auto`):** Ağdaki aktif İHA sayısına göre formasyon şablonu otomatik seçilir (4: Kare, 3: Üçgen, 2: Çizgi, diğer: V).
* **Hungarian + Salınımsız Laplacian Consensus:** Toplam uçuş mesafesini en aza indiren hedef eşleştirmesinin ardından, ölü bölge (**deadband: 0.5 m**) ve doyum (**clamping: 0.4 m**) korumalı orantısal konsensüs düzeltmesi uygulanır.
* **Heartbeat ve Failsafe (RTL):** 3.0 saniye boyunca sinyal alınamayan düğümler sürüden düşürülür; uçuş sırasında ağda tek kalma veya kritik batarya (`< %15`) durumunda araç otomatik olarak **RTL** moduna geçer.

---

## Sistem Mimarisi ve Ağ Topolojisi

Her İHA düğümü, thread-safe (`threading.Lock`) ortak bir `activeDrones` sözlüğü etrafında **4 daemon iş parçacığı** ve 1 ana durum raporlama döngüsü ile çalışır.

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
    WAITING_SWARM --> ARMED : N ≥ 4 -> GUIDED ve ARM
    ARMED --> TAKEOFF : Bariyer (Tümü ≥ ARMED ve N ≥ 4)
    TAKEOFF --> AIRBORNE : İrtifa ≥ 14.25 m (%95)
    AIRBORNE --> MISSION : Bariyer (Tümü ≥ AIRBORNE)
    AIRBORNE --> RTL : Failsafe (N ≤ 1 veya Batarya < %15)
    MISSION --> RTL : Failsafe (N ≤ 1 veya Batarya < %15)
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
    G --> L["Laplacian (L = D - A) ve<br/>Fiedler Değeri (lambda_2)"]
    L --> P["Formasyon Şablonu Üret<br/>ve 2D Rotasyon Uygula"]
    P --> H["Hungarian Ataması<br/>(Minimum Öklid Mesafesi)"]
    H --> K["Laplacian Consensus<br/>u_i = -kc * (L * xi)_i"]
    K --> DB{"Hedefe mesafe < 0.5 m?"}
    DB -->|"Evet"| Z["Düzeltme = (0, 0)<br/>Deadband"]
    DB -->|"Hayır"| CL["Sınırla: ||u_i|| ≤ 0.4 m<br/>Clamping"]
    Z --> SUM["Nihai ENU Hedefi<br/>target + correction"]
    CL --> SUM
    SUM --> GPS["ENU -> Global GPS<br/>(Centroid Referanslı)"]
    GPS --> MAV["PyMAVLink #86 Gönder<br/>(SET_POSITION_TARGET_GLOBAL_INT)"]
    MAV --> S
```

### Matematiksel Temeller

1. **Centroid ve ENU Dönüşümü:** Aktif İHA'ların enlem, boylam ve irtifa ortalaması anlık merkez (centroid) kabul edilir. Düz dünya (flat-earth) yaklaşımıyla yerel **East-North-Up (ENU)** koordinatlarına geçilir:

   $$\text{North} = \Delta\text{lat} \cdot 111139.0, \quad \text{East} = \Delta\text{lon} \cdot 111320.0 \cdot \cos(\text{lat}_{\text{ref}}), \quad \text{Up} = \text{alt} - \text{alt}_{\text{ref}}$$

2. **Laplacian Matrisi ve Fiedler Değeri:** Aktif düğümler arasında tam bağlı komşuluk matrisi ($A = \mathbf{1}\mathbf{1}^T - I$) ve derece matrisi ($D$) kullanılarak $L = D - A$ hesaplanır. Sıralı özdeğerlerden ikincisi olan $\lambda_2 > 10^{-4}$ koşulu grafın bağlantılı olduğunu doğrular.

3. **Parametrik Şablonlar ve 2D Rotasyon:** Aktif sayıya ($N$) göre oluşturulan taban noktaları, $\theta$ (`formation_heading`) açısıyla döndürülür:

   $$x' = x\cos\theta - y\sin\theta, \quad y' = x\sin\theta + y\cos\theta$$

   | `formation_type` | Tetikleme (`auto`) | Geometri ($s = 5.0\text{ m}$) |
   | :--- | :---: | :--- |
   | `square` | $N = 4$ | Kenar uzunluğu $s$ olan kare ($\pm s/2, \pm s/2$) |
   | `triangle` | $N = 3$ | Yarıçapı $r = s/\sqrt{3}$ olan eşkenar üçgen (90°, 210°, 330°) |
   | `line` | $N = 2$ | X ekseni üzerinde merkezlenmiş doğrusal dizilim |
   | `v` | Diğer $N$ | Lider önde, yanlarda $0.7s$ adımlı V dizilimi |
   | *(Yedek)* | Uyumsuz manuel tip | Yarıçapı $0.8s$ olan çember dizilimi |

4. **Hungarian Ataması:** Mevcut ENU konumları ile hedef formasyon noktaları arasında $N \times N$ Öklid mesafe maliyet matrisi oluşturulur ve `scipy.optimize.linear_sum_assignment` ile toplam mesafeyi minimize eden birebir eşleme seçilir.

5. **Laplacian Consensus (Birikimsiz / P-Kontrol):** Her düğümün ofsetten arındırılmış sanal merkez konumu $\xi_i = p_i - \delta_i$ tanımlanır ve anlık düzeltme vektörü hesaplanır:

   $$u_i = -k_c (L\xi)_i = -k_c \sum_{j=1}^{N} L_{ij}(p_j - \delta_j)$$

   * **Deadband:** İHA kendi hedefine `< 0.5 m` yaklaştığında salınımı önlemek için $u_i = (0, 0)$ döndürülür.
   * **Clamping:** $\Vert{}u_i\Vert{} > 0.4\text{ m}$ ise vektör $0.4\text{ m}$ genliğine ölçeklenir.

6. **MAVLink Hedef Komutu:** Nihai ENU hedefi tekrar GPS'e çevrilip `SET_POSITION_TARGET_GLOBAL_INT` (**#86**) mesajıyla (`MAV_FRAME_GLOBAL_RELATIVE_ALT_INT`) gönderilir. Kullanılan `type_mask = 0b0000111111111000` yalnızca konum alanlarını (`lat`, `lon`, `alt`) etkinleştirir; hız, ivme ve yaw alanlarını yok sayar.

---

## Önemli Yapılandırma Parametreleri

| Parametre | Varsayılan Değer | Açıklama |
| :--- | :---: | :--- |
| `EXPECTED_SWARM_SIZE` | `4` | Kalkış bariyerinin açılması için gereken İHA sayısı |
| `TARGET_ALTITUDE` | `15.0 m` | Görev uçuş irtifası (kalkış tamamlanma eşiği `%95`) |
| `formation_spacing` | `5.0 m` | Formasyon içi İHA'lar arası referans aralık ($s$) |
| `target_speed_mps` | `1.5 m/s` | Hedef yer hızı (`groundspeed`) |
| `WPNAV_ACCEL` | `100 cm/s²` | Yatay ivmelenme limiti ($1.0\text{ m/s}^2$) |
| `consensus_gain` ($k_c$) | `0.05` | Laplacian konsensüs orantısal kazancı |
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
* **Saat Senkronizasyonu:** Farklı bilgisayarlarda (ör. 4 ayrı companion computer) çalıştırılacaksa eşzamanlı 10 saniyelik geçişler için sistem saatlerinin NTP veya GPS zamanı ile senkronize olması gerekir.
