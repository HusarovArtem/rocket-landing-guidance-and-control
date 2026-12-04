# Założenia modelu fizycznego

Ten plik opisuje decyzje modelowe przyjęte na początku projektu, zgodnie z
`thesis/plan_original.md` (sekcja 2). Każda zmiana tych założeń w trakcie projektu
powinna być tutaj odnotowana, żeby rozdział metodologii w pracy dyplomowej był
zgodny z tym, co faktycznie zaimplementowano.

## Układ współrzędnych

Lokalny układ inercjalny, lądowisko w początku układu:

- `x` — wschód
- `y` — północ
- `z` — pionowo w górę
- grawitacja działa wzdłuż ujemnej osi `z`

## Wektor stanu

```
state = [x, y, z, vx, vy, vz, m, alpha, beta]
```

9 liczb: pozycja (3), prędkość (3), aktualna masa (1), kąt wychylenia wektora
ciągu (2). **Aktualizacja (krok 50):** `alpha`/`beta` zostały przeniesione
ZE sterowania DO stanu — kąt wychylenia siłownika TVC/gimbal nie jest już
czymś, co regulator ustawia od nowa co krok, tylko czymś, co ZMIENIA SIĘ W
CZASIE z ograniczoną prędkością kątową (realistyczny model siłownika),
dlatego musi być częścią stanu, nie sterowania. Przed krokiem 50 stan miał
7 liczb (bez `alpha`, `beta`).

## Wektor sterowania

```
control = [thrust, alpha_rate, beta_rate]
```

- `thrust` — wartość ciągu silnika [N]
- `alpha_rate`, `beta_rate` — PRĘDKOŚCI kątowe [rad/s], z jaką kąt wychylenia
  wektora ciągu (teraz w stanie) ma się zmieniać; ograniczone przez nowy
  parametr `max_tilt_rate` (`params.py`, krok 50). Przed krokiem 50 te dwie
  pozycje były samymi KĄTAMI (`alpha`, `beta`), ustawianymi bezpośrednio.

Jednostkowy wektor kierunku ciągu:

```
d(alpha, beta) = [sin(alpha) * cos(beta), sin(beta), cos(alpha) * cos(beta)]
```

(ma długość 1 dla każdych `alpha`, `beta` — to jest matematyczna właściwość tej
parametryzacji, warto to sprawdzić testem).

## Co jest UWZGLĘDNIONE w pierwszej wersji modelu

- Grawitacja, stała, wzdłuż `-z`.
- Zmienna masa (zużycie paliwa proporcjonalne do ciągu, przez impuls właściwy).
- Ograniczony ciąg (`Tmin <= T <= Tmax`).
- Ograniczony kąt odchylenia wektora ciągu od pionu, z ograniczoną
  prędkością kątową wychylenia (krok 50 — realistyczny model siłownika
  TVC/gimbal, p. "Wektor stanu" powyżej).
- Trójwymiarowy ruch środka masy.

## Co jest JAWNIE WYŁĄCZONE / UPROSZCZONE w pierwszej wersji

- **Brak oporu aerodynamicznego w modelu wewnętrznym MPC** — `F_D = 0`
  tam zawsze. **Aktualizacja (krok 49):** opór aerodynamiczny (opcjonalne
  rozszerzenie wspomniane poniżej) został dodany, ale WYŁĄCZNIE do
  rzeczywistej fizyki symulatora (nigdy do modelu MPC) — celowo, by
  zbadać odporność regulatora na tę niezgodność modelu (p. rozdział
  9.6 w `thesis/docx/rozdzial_09_10_11_dodatki_szkielet.md`). Sam ten
  opór jest też uproszczony: proporcjonalny do kwadratu prędkości, ale
  BEZ zależności od wysokości/gęstości atmosfery — gęstość powietrza
  nie zmniejsza się z wysokością w tym modelu.
- **Brak PEŁNEJ dynamiki orientacji (6-DoF)** — korpus rakiety jest umownie
  "ustawiony", nie obraca się; kierunek ciągu jest sterowany bezpośrednio jako
  wektor jednostkowy, bez modelowania momentów bezwładności, momentów
  obrotowych czy kwaternionów. **Aktualizacja (krok 50):** dodano jednak
  ograniczoną PRĘDKOŚĆ KĄTOWĄ wychylenia tego wektora (realistyczny model
  siłownika TVC/gimbal — kąt `alpha`/`beta` nie może się już zmienić
  natychmiast, tylko z ograniczoną prędkością `max_tilt_rate`, p. sekcje
  "Wektor stanu"/"Wektor sterowania" powyżej). To NIE jest 6-DoF (wciąż brak
  obrotu samego korpusu, momentu bezwładności, momentów obrotowych) — tylko
  mały, realistyczny dodatek do modelu siłownika, zgodnie z
  `thesis/plan_original.md`'s wyraźnym wykluczeniem pełnego 6-DoF.
- **Brak dynamiki cieczy w zbiornikach, elastyczności korpusu, turbomaszyn silnika.**

Te uproszczenia są świadome i opisane w `thesis/plan_original.md` (sekcja 1,
"Czego nie trzeba uwzględniać w pierwszej wersji").

## Parametry pojazdu

Na początku parametry edukacyjnego modelu rakiety będą zwykłymi polami w klasie
Python (`src/rocket_landing/params.py`), nie plikiem YAML — to prostsze dla kogoś,
kto uczy się Pythona. Migracja do `configs/*.yaml` jest zaplanowana w Fazie E
(eksperymenty), gdy potrzebne będzie łatwe przełączanie scenariuszy.
