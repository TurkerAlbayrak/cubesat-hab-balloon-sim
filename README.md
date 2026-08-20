# CubeSat HAB Balloon Simulator

Tek dosyalık, MATLAB tabanlı gelişmiş bir Yüksek İrtifa Balonu (High-Altitude Balloon, HAB) ve CubeSat 6 serbestlik dereceli (6-DOF) uçuş fiziği simülatörü. Simülasyon; balon çıkışını, patlamayı, paraşütle inişi ve CubeSat'in tam öteleme + dönme dinamiğini tek bir betikte modeller.

<img width="1843" height="1127" alt="image" src="https://github.com/user-attachments/assets/e7072bfd-547d-4dc3-94ad-038c10a97802" />
<img width="1555" height="1068" alt="image" src="https://github.com/user-attachments/assets/9bb8a090-b728-4503-8eed-da133af4c66d" />
<img width="1557" height="1066" alt="image" src="https://github.com/user-attachments/assets/4cc3bc59-bb89-4800-ac1e-d8dc145d796e" />
<img width="1487" height="992" alt="image" src="https://github.com/user-attachments/assets/7cb89ce6-9b41-46a2-a785-3cb42cd19421" />
<img width="1791" height="1002" alt="image" src="https://github.com/user-attachments/assets/f2f7a07b-2d90-4e37-bf31-278c754218b8" />

## Özellikler

- Standart atmosfer modeli: sıcaklık, basınç, yoğunluk, ses hızı ve viskozite
- İdeal gaz yasasına göre helyum genleşmesi
- Çapa bağlı balon patlaması
- İrtifaya bağlı yer çekimi değişimi
- Dünya'nın dönüşünden kaynaklanan Coriolis ivmesi
- 3 eksenli, irtifaya bağlı rüzgar modeli ve yumuşak hamleler (gust)
- Bağıl hava hızı hesabı
- Balon aerodinamik sürüklemesi
- Yumuşak (şoksuz) paraşüt açılma modeli
- Paraşüt sürükleme kuvveti
- Tam 6-DOF öteleme ve dönme dinamiği
- Kuaterniyon tabanlı yönelim (attitude) yayılımı
- Köşegen dışı terimler dahil tam atalet tensörü
- CubeSat üzerinde aerodinamik kuvvet ve basınç merkezi (CP) torku
- Paraşüt/tether bağlantı noktası tork yaklaşımı
- Yer çekimi gradyanı torku
- İrtifaya bağlı atmosferik yönelim sönümlemesi
- Sensöre hazır gerçek (true) durum çıktıları
- Detaylı grafikler, uçuş özeti ve balon genleşme tablosu

## Gereksinimler

- MATLAB (R2016b veya üzeri önerilir)
- Ek bir toolbox gerekmez — betik yalnızca MATLAB'in temel fonksiyonlarını kullanır (Aerospace Toolbox gerekli değildir)

## Kullanım

Depoyu klonlayın veya `cubesat_hab_balloon_sim.m` dosyasını indirin, ardından MATLAB'de çalıştırın:

```matlab
cubesat_hab_balloon_sim
```

Betik tamamen bağımsızdır; ek girdi dosyası veya kurulum gerektirmez. Çalıştırıldığında:

1. Balon patlayana kadar çıkış (ascent) fazını simüle eder
2. Patlama noktasından yere inene kadar paraşütlü iniş (descent) fazını simüle eder
3. Konsola uçuş özetini ve balon genleşme tablosunu yazdırır
4. Yörünge, irtifa, tutum (attitude), kuvvetler ve atmosfer koşullarını gösteren birden fazla figür üretir
5. İsteğe bağlı olarak basit bir 3 boyutlu uçuş/tutum animasyonu oynatır

## Durum Vektörü ve Referans Çerçeveleri

Simülasyon aşağıdaki durum vektörünü entegre eder:

```
X = [rx ry rz vx vy vz qw qx qy qz wx wy wz]'
```

- **Dünya çerçevesi (World frame):** x = Doğu, y = Kuzey, z = Yukarı (ENU)
- **Gövde çerçevesi (Body frame):** x, y, z = CubeSat gövde eksenleri
- **Kuaterniyon:** gövdeden dünyaya (body -> world) dönüşümü temsil eder

## Model Parametreleri

Başlıca fiziksel parametreler dosyanın üst kısmındaki `p` yapısında (struct) tanımlıdır ve kolayca düzenlenebilir:

- Balon başlangıç ve patlama çapı
- Balon, faydalı yük (payload), uçuş treni ve paraşüt kütleleri
- Paraşüt çapı ve sürükleme katsayısı
- CubeSat gövde boyutları ve tam atalet tensörü
- Basınç merkezi ve paraşüt bağlantı noktası ofsetleri
- Fırlatma enlemi ve başlangıç tutum/açısal hız koşulları

Helyum kütlesi, istenen başlangıç balon çapından deniz seviyesi koşullarına göre otomatik olarak hesaplanır.

## Çıktılar

Betik, aşağıdakileri içeren dört ayrı figür penceresi üretir:

- **Uçuş Fiziği:** 3B yörünge, irtifa/dikey hız, balon genleşmesi, dinamik basınç, rüzgar profili, paraşüt açılma oranı
- **Tutum (Attitude):** Roll/pitch/yaw açıları, gövde açısal hızı, atmosfer yoğunluğu, irtifaya bağlı yer çekimi
- **Kuvvetler:** Kaldırma kuvveti, sürükleme bileşenleri, bağıl/yer hızı karşılaştırması, dönme (tumbling) oranı
- **Atmosfer:** Sıcaklık, basınç, yoğunluk ve ses hızının irtifaya göre değişimi

Ayrıca konsola aşağıdaki gibi bir uçuş özeti yazdırılır:

- Başlangıç helyum kütlesi, çıkış ve iniş toplam kütleleri
- Patlama irtifası ve zamanı
- İniş konumu ve mesafesi
- Son irtifa, dikey hız, yer hızı ve açısal hız
- Maksimum bağıl hava hızı ve dinamik basınç

## Notlar

- Dosya adındaki ve kod içi yorumlardaki bazı açıklamalar Türkçedir ("TEK DOSYA / TEK TIKLA CALISTIRMA" — tek dosya, tek tıkla çalıştırma).
- Animasyon isteğe bağlıdır; `makeAnimation` değişkeni `false` yapılarak kapatılabilir, fiziksel simülasyonun sonucunu etkilemez.
- Simülasyon olay tabanlı (event-based) `ode45` çözücüsü kullanır; balon patlaması ve yere iniş, entegrasyonu sonlandıran olaylar olarak tanımlanmıştır.

## Lisans

Bu depoda bir lisans dosyası belirtilmemiştir. Kullanmadan veya dağıtmadan önce depo sahibiyle iletişime geçmeniz önerilir.

Initial helium mass : 0.7526 kg

Ascent total mass : 3.7326 kg

Descent total mass : 1.4800 kg

Initial balloon volume : 4.445 m^3

Initial balloon diameter : 2.04 m

Burst diameter : 8.00 m

Burst altitude : 29.23 km

Burst time : 68.89 min

Burst altitude : 29.23 km

Burst time : 68.89 min

Landing X : -46662.0 m

Landing Y : -89822.3 m

Landing distance : 101.22 km

Final altitude : -0.00 m

Final vertical speed : -3.76 m/s

Final ground speed : 4.15 m/s

Final angular speed : 295.290 deg/s

Max relative airspeed : 28.38 m/s

Max dynamic pressure : 17.11 Pa

============================================================

SIMULATION COMPLETE.

============================================================



============================================================

BALLOON EXPANSION

============================================================

Altitude Pressure Temperature Diameter

------------------------------------------------------------

0 m 101325 Pa 288.15 K 2.04 m

5000 m 54020 Pa 255.65 K 2.42 m

10000 m 26436 Pa 223.15 K 2.93 m

15000 m 12045 Pa 216.65 K 3.77 m

20000 m 5475 Pa 216.65 K 4.91 m

25000 m 2511 Pa 221.65 K 6.41 m

29227 m 1317 Pa 225.88 K 8.00 m
