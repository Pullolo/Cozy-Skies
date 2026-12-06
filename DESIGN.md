# Gra o myśliwcach – dokument projektowy

Wersja robocza z 6.12.2026. Zebrane pomysły z burzy mózgów, uporządkowane. To nie jest sztywny plan, tylko kierunek.

---

## 1. Wizja w jednym akapicie

Gra o lataniu. Myśliwce w atmosferach różnych planet i w kosmosie, z modelem lotu, który jest **realistyczny, ale bardzo przyjemny**, tak jak jazda w Cozy Rally. Chodzi o uczucie dynamicznych dogfightów, manewrów, flar i close calli („jak Tom Cruise”). Walka jest groźna, a najważniejszy jest **ruch**: pilot przeżywa, bo lata lepiej i mądrzej wybiera walki, a nie dlatego, że ma więcej HP. Kampania ma sens fabularny i prawdziwe konsekwencje. Na ziemi gracz nic nie robi poza atakowaniem celów naziemnych i wspieraniem wojsk z powietrza. Duże okręty jak w Dreadnought dochodzą później.

**Filary:**

1. Latanie sprawia frajdę samo w sobie.
2. Każda walka jest ryzykiem; stealth i movement są ważniejsze niż siła ognia.
3. Decyzje i porażki mają trwałe skutki.
4. Proste modele, piękne światło i atmosfera.

---

## 2. Technologia

- **Rust + macroquad**, sprawdzone przy Cozy Rally (https://github.com/pullolo/cozy-rally).
- Wszystko generowane w kodzie: modele, teren, niebo, dźwięk silników, muzyka. Zero plików graficznych i dźwiękowych.
- Do przeniesienia z Cozy Rally: podejście do renderingu (shadery, postprocess, pogoda), syntezator dźwięku, proceduralne światy, architektura multiplayer (serwer bez grafiki).
- Nowe rzeczy: pełne obroty 3D (kwaterniony), fizyka lotu 6DOF, kamera lotnicza, duża skala świata (precyzja float przy dużych odległościach, np. floating origin).
- Struktura jak w Cozy Rally: rdzeń symulacji bez grafiki (`core`), osobno gra/renderer, później sieć.

---

## 3. Grafika

**Zasada:** proste geometrycznie, ale dopracowane w świetle, kolorze i atmosferze. Cozy Rally wygląda dobrze dzięki oświetleniu, nie dzięki liczbie polygonów.

**Co działa w Cozy Rally (`render/shaders.rs`, `post.rs`, `weather.rs`) i przechodzi dalej:**

- Miękkie oświetlenie: ambient półsferyczny (niebo/ziemia), cienie nigdy czarne (chłodny odcień nieba), światło wypełniające z przeciwnej strony słońca, cienie PCF, ambient occlusion.
- Rim light i połysk, które dają prostym bryłom wyraźną sylwetkę.
- Perspektywa powietrzna: mgła ocieplająca się w stronę słońca.
- Postprocess: bloom z maską emisji, color grading per biom (split toning), winieta, smugi prędkości, MSAA/FXAA.
- Pogoda w shaderze: śnieg na górnych ścianach, mokrość, pioruny, zachmurzenie, wiatr.

**Statki:**

- Proste bryły z ostrymi, fazowanymi krawędziami, twarde cieniowanie (flat normals).
- Detale: panele, wloty, klapy, emisyjne elementy (dysze, dopalacz, światła pozycyjne, kokpit) świecące przez bloom.
- Ruchome powierzchnie sterowe widoczne na modelu.

**Planety i pogoda:**

- Każda planeta jako „biom” z własnym gradingiem: kolor nieba, gęstość i barwa mgły, liczba i typ słońc.
- Pogoda: burze piaskowe, kwaśne chmury, burze z piorunami, zorze, śnieżyce. Może wpływać na radar i stealth.
- Przejście na orbitę: mgła i niebo wygasają z wysokością, potem horyzont z poświatą atmosfery wokół planety.

**Kosmos:**

- Proceduralne mgławice i gwiazdy w tle.
- Czarna dziura z pierścieniem akrecyjnym i soczewkowaniem w shaderze.
- Pasy asteroid przy planetach: instancjonowane bryły i pył łapiący światło.

---

## 4. Model lotu – serce gry

**Atmosfera:**

- Fizyka bryły sztywnej 6DOF ze stałym krokiem symulacji.
- Uproszczona aerodynamika: siła nośna zależna od kąta natarcia z przeciągnięciem, opór (pasożytniczy i indukowany), poślizg boczny, momenty od powierzchni sterowych, tłumienie obrotów.
- Ciąg silnika z bezwładnością rozkręcania, dopalacz, gęstość powietrza malejąca z wysokością.
- Energia jako waluta: ostry skręt kosztuje prędkość, a nie jest darmowym obrotem o 90°.
- Przeciążenie: limit G konstrukcji i pilota, szarzenie ekranu (G-LOC).
- Podwozie, hamulce, klapy, hamulec aerodynamiczny; start z pasa i lądowanie.

**Kosmos:**

- Ruch newtonowski: statek leci dalej po wyłączeniu silników, można się obrócić i strzelać do tyłu.
- Opcjonalny flight assist (jak w Elite), który trzyma kurs i hamuje dryf.

**Przejście atmosfera ↔ orbita:** rosnąca prędkość, słabnąca nośność, zmiana zachowania statku, cisza orbity.

**Przyjemność bez spłycenia:**

- **Sterowanie instruktorem** (jak mysz w War Thunderze): celujesz, gdzie chcesz lecieć, a system sam koordynuje lotki, ster wysokości i kierunku w granicach fizyki.
- **Czucie krawędzi**: drgania i dźwięk przy granicy przeciągnięcia, szum powietrza rosnący z prędkością, praca kamery przy przeciążeniu.
- Wybaczające wyprowadzanie z przeciągnięcia na niższych poziomach.
- **Suwak wspomagań od Cozy do Sim**, jak w rally: od instruktora i auto-trymu po pełne ręczne sterowanie.

---

## 5. Typy myśliwców

- **Klasyczne odrzutowce** (w stylu F-22, F-35): start z pasa startowego, świetne w atmosferze, słabe lub bezużyteczne w kosmosie.
- **Myśliwce VTOL / kosmiczne** (w stylu TIE Fightera, X-winga): start w miejscu, latają i w atmosferze, i w kosmosie.
- Różna zdolność opuszczania atmosfery: jedne mają z tym problem, inne wychodzą na luzie.
- Niektóre mają hipernapęd, niektóre są ekstremalnie szybkie.
- Role: lekkie przechwytujące, ciężkie myśliwce, bombowce, stealth.

---

## 6. Walka

- Rakiety z prawdziwym naprowadzaniem: IR i radarowe.
- Uniki: manewr, flary, chaff, lot nisko w kanionach, notching.
- Ostrzeżenia RWR dźwiękiem: namierzanie, odpalenie.
- Działko ze znacznikiem wyprzedzenia, ograniczona amunicja.
- Uszkodzenia, które czuć: przestrzelone skrzydło ściąga, zniszczony silnik słabnie.

---

## 7. Trudność, stealth i movement

**Zasada:** 1 na 8 to nie jest uczciwa walka. Już 1v1 to realne ryzyko.

**Śmiertelność:**

- Jedna dobra rakieta lub seria z działka może zabić, gracza i wroga. Zero gąbek na pociski.
- Wrogowie latają porządnie: walka energią, nożyce, pułapki w parach.
- 1v2 bez przewagi oznacza ucieczkę albo kombinowanie.

**Stealth i wykrywanie:**

- Radar działa w obie strony: widzi daleko, ale zdradza pozycję. Wyłączony chowa, ale zostają pasywne czujniki.
- Ciepło: dopalacz i duży ciąg robią z ciebie jasny cel dla IR; lot na niskim ciągu jest cichy.
- Teren: kaniony i lot nisko chowają przed radarem; na orbicie cień planety i pola asteroid.
- Sylwetka: statki stealth mają małą sygnaturę, ale otwarte komory i podwieszane uzbrojenie ją zwiększają.
- Strefy radarów i patrole do ominięcia, oślepienia albo cichego zniszczenia.

**Movement jako serce gry:**

- Walka energią: wysokość i prędkość to waluta, kto ma więcej, dyktuje warunki.
- Manewry działają, bo działa fizyka: Immelmann, split-S, nożyce, high yo-yo; w kosmosie obrót o 180° ze strzałem do tyłu.
- Unik rakiety ruchem (beam, ostre cięcie w ostatniej chwili) działa lepiej niż spam flarami.
- Close calle wynagradzane: przelot tuż nad ziemią czy między wrogami może zgubić pościg.

---

## 8. Misje

**Przykładowa misja od wlotu do skoku:**

1. Wlot nisko pod radarem, zniszczenie celu (wyrzutnia, radar, konwój).
2. Alarm, startują przechwytujące, dogfight w atmosferze.
3. Ucieczka na orbitę.
4. Blokada na orbicie, jammer blokuje hipernapęd: zniszcz go, ucieknij z zasięgu albo wygraj walkę.
5. Ładowanie skoku pod ostrzałem i wyskok.

**Inne typy:** black ops „wyeliminuj cel”, eskorta wojsk naziemnych, wsparcie z powietrza dla przegrywającej drużyny, niszczenie wyrzutni rakiet, przechwytywanie bombowców, obrona bazy, misje ratunkowe zestrzelonych pilotów.

---

## 9. Fabuła i konsekwencje

**Cel:** zamiast pętli „przyleć, zniszcz” kampania z sensem, w której błędy mają prawdziwe skutki.

**Punkt wyjścia (faworyt): dezerterzy.** Eskadra odmawia wykonania rozkazu i ucieka, ścigana przez własną flotę. Budujecie siły od zera: kradniecie i zdobywacie statki, uciekacie przez hipernapęd, a docelowo zdobywacie własny niszczyciel. Alternatywy: przegrywająca strona w ciągłym odwrocie albo najemnicy z reputacją u frakcji.

**Dynamiczna wojna** (jak Falcon 4.0 / Wing Commander):

- Mapa sektora z planetami, frontami i zasobami; wojna toczy się także bez gracza.
- Misje wynikają z sytuacji na froncie, a ich wynik ją zmienia.
- Niezniszczona wyrzutnia oznacza ostrzał własnych oddziałów w kolejnej misji.
- Stracony konwój z paliwem oznacza braki rakiet i części; część maszyn zostaje w hangarze.
- Utracona baza z pasem startowym oznacza, że klasyczne odrzutowce nie mają skąd startować; zostają VTOL-e.

**Konsekwencje:**

- Statki można stracić na stałe albo na długą naprawę.
- Skrzydłowi z imionami, charakterem i doświadczeniem; mogą zginąć, a weterana nie zastąpi świeżak.
- Katapultowanie: lądujesz na wrogiej planecie, potrzebna misja ratunkowa albo niewola.
- Czasem lepiej uciec i stracić cel niż wszystko.
- Wybory w kluczowych momentach (rozkaz czy sumienie, skrzydłowy czy cel) i kilka zakończeń.

---

## 10. Świat

- Kilka układów z wieloma planetami.
- Planety zmieniają sposób latania: gęsta lub rzadka atmosfera, grawitacja, burze.
- Pola asteroid, przestrzeń orbitalna, tła z mgławicami i czarnymi dziurami.

---

## 11. Kolekcja i progresja

- Hangar, statki zdobywane, kradzione i odblokowywane w kampanii.
- Ulepszenia i wyposażenie: rodzaje rakiet, flary, chaff, silniki, czujniki.
- Warianty i malowania (proceduralnie, prawie za darmo).
- Statki można stracić, więc kolekcja ma wagę.
- Później własna flota okrętów.

---

## 12. Duże okręty (później)

- Sterowanie jak w Dreadnought: wolne, ciężkie, z zarządzaniem energią i ostrzałem burtowym.
- Przylot na pole bitwy niszczycielem.
- Wypuszczanie myśliwców sterowanych prostym AI.
- Przesiadka do własnego myśliwca i lot samemu.

---

## 13. Multiplayer (później)

- Co-op 1–4 graczy w kampanii lub misjach, na bazie serwera z Cozy Rally.
- Ewentualnie dogfighty PvP.

---

## 14. Kolejność prac

1. **Proof of concept:** jeden odrzutowiec, lotnisko, start i lądowanie, dobra fizyka lotu, jedna proceduralna planeta. Dostrajać, aż samo latanie wciąga.
2. Rakiety, flary, działko i boty.
3. Stealth i czujniki (radar, ciepło, teren).
4. Lot w kosmosie i przejście na orbitę.
5. Kolejne typy myśliwców (VTOL / kosmiczne), kolekcja.
6. Kampania: dynamiczna wojna, fabuła, konsekwencje.
7. Multiplayer co-op.
8. Duże okręty.
