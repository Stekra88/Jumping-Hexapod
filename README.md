## R&D Roadmapa projektu

**Stav projektu:** $${\color{yellow}Fáze\space1 – Rešerše \space a \space teoretický \space koncept}$$

**Podrobnosti a zpracované fáze + výstupy lze sledovat [ZDE](https://github.com/Stekra88/Jumping-Hexapod/wiki)**

### Fáze 1: Rešerše, koncept a dimenzování *(Právě probíhá)*
- [ :heavy_check_mark: ] **Rešerše robotů:** 4-nohé roboty, hexapody, stavba nohy, její kinematická struktura, využití lankového převodu.
- [ :heavy_check_mark: ] **Rešerše pohonů:** Analýza kvazipřímých pohonů (QDD), lankového převodu (Capstan drive) a ostatních druhů převodů.
- [ :heavy_check_mark: ] **Geometrie končetiny:** Stanovení hmotnostního modelu.
- [ :heavy_check_mark: ] **Teoretické výpočty:** Stanovení odhadem potřebného krouticího momentu, otáček a výkonu aktuátoru pro potřebné zrychlení při odrazu a dopadu.

### Fáze 2: Simulační prostředí & Matematický model (MuJoCo)
- [ :heavy_check_mark: ] **Základní model v MuJoCo:** Vytvoření 1D modelu jedné nohy / zkušebního rigu pro pár protilehlých nohou na svislém vedení.
- [ :heavy_check_mark: ] **Základní řízení:** Polohování, řízení modelu 
- [ :heavy_check_mark: ] **Řízení dopadu (Dampening):** Návrh impedančního řízení v ose Z.
- [ - ] **Ověření vhodnosti aktuátorů**
- [ - ] **Nalezení vhodné konfigurace pro daný aktuátor**

### Fáze 3: Návrh hardwaru & Výroba 1. demonstrátoru
- [ - ] **Výběr komponent:** Specifikace brushless motoru a řídicí jednotky s podporou CAN-FD.
- [ - ] **Konstrukce v CAD:** Návrh lankového převodu a prostorově úspornou sektorovou kladkou.
- [ - ] **Stavba kloubu:** Výroba a sestavení jednoho fyzického kloubu (3D tisk / hliníkové díly, uhlíkové trubičky).

### Fáze 4: Testování 1D kloubu & Navazující bakalářská práce
- [ - ] **Ověření funkce kloubu:** Fyzické otestování řízení polohy a demonstrace zpětné poddajnosti.
- [ - ] **Pádový test:** Jednoduchá fyzická zkouška absorpce nárazu na jednom kloubu. Na obou kloubech.
- [ - ] **Stavba 1D dvousetového rigu:** Realizace zkušebního standu pro pár nohou (resp. jednu nohu) a porovnání naměřených dat se simulací v MuJoCo.
---

### CODE NAME: 
projekt **H.A.D.R - hexapod arachnid dampening repulsion**
