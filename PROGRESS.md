# PROGRESS — płaska lista kroków (bez tygodni)

> To jest nasza pamięć projektu między sesjami. Zawsze zaczynamy sesję od
> sprawdzenia tego pliku: co jest zrobione, co jest "AKTUALNY KROK".
> Pełny opis zadania: `thesis/plan_original.md`. Założenia modelu:
> `docs/assumptions.md`.
>
> Mechanika: kroki konfiguracyjne/dokumentacyjne robi Claude bezpośrednio.
> Kroki z kodem fizyki/regulatorów/MPC trafiają do `CODE_TO_BE_REWRITTEN.py`
> (plik-scratchpad w katalogu głównym, w `.gitignore`) — tam jest kod z komentarzami
> po angielsku do ręcznego przepisania do właściwego pliku projektu. Po przepisaniu
> i odpaleniu, zgłaszasz wynik, a ja odhaczam krok i podaję następny.

**AKTUALNY KROK: 56 (kroki 51-55 zrobione — Faza F w toku; polerowanie pracy + parytet Guidance + usuwanie narracji "dziennika iteracji" + testy/wykresy zlecone do `CODE_TO_BE_REWRITTEN.py`)**

## Faza A — Setup i porządki

- [x] 1. Uporządkowanie starych plików: `main.py` usunięty (boilerplate PyCharm),
      stary tutorial 1D zarchiwizowany do `thesis/archive_pycharm_1d_tutorial.md`,
      `README.md` zastąpiony krótkim przeglądem projektu.
- [x] 2. Oryginalny opis pracy zapisany do `thesis/plan_original.md`.
- [x] 3. `pyproject.toml` wypełniony (metadane + zależności: numpy, scipy,
      matplotlib, casadi, pytest jako dev-extra).
- [x] 4. Smoke test instalacji: `import numpy, matplotlib, pytest` działa
      (numpy 2.5.4, matplotlib 3.11.2, pytest 9.1.1, Python 3.14.8).
- [x] 5. CasADi zainstalowany (3.8.1) i przetestowany: toy problem optymalizacji
      (`min (x-1)^2+(y-2)^2`) rozwiązany przez IPOPT, wynik `x=1, y=2` ✓.
      Brak problemów z instalacją na tej maszynie (macOS, Python 3.14, arm64).
- [x] 6. Szkielet pakietu: `src/rocket_landing/__init__.py` utworzony.
- [x] 7. `PROGRESS.md` i `CODE_TO_BE_REWRITTEN.py` utworzone, `.gitignore`
      zaktualizowany (ignoruje scratchpad + standardowe śmieci Python).
- [x] 8. Założenia modelu zapisane w `docs/assumptions.md`.

*Punkt kontrolny Fazy A: środowisko gotowe, żadnych niespodzianek z instalacją
CasADi/IPOPT, struktura katalogów na miejscu.* ✅ ZALICZONY

## Faza B — Fizyka i symulator (bez regulatora)

- [x] 9. Klasa parametrów rakiety (`src/rocket_landing/params.py`): masa, masa
      własna, max ciąg, Isp, g0, max kąt odchylenia — zwykłe pola Python.
      Sprawdzone w konsoli Python: `print(p.initial_mass, p.dry_mass,
      p.max_thrust, p.max_tilt_angle)` → `25000.0 22000.0 400000.0
      0.3490658503988659` ✓.
- [x] 10. Funkcja grawitacji / swobodny spadek (najprostsza możliwa `dynamics`).
      Zweryfikowana w konsoli, poprawiony błąd transkrypcji (acceleration miał
      2 elementy zamiast 3, przez literówkę `0.0 - params.g` zamiast
      `0.0, 0.0 - params.g`).
- [x] 11. Funkcja wektora kierunku ciągu `d(alpha, beta)` + ręczne sprawdzenie
      długości = 1. Zweryfikowana w konsoli: `d(0,0)=[0,0,1]`,
      `d(max_tilt,0)=[0.342, 0, 0.9397]`, `norm(d(0.4,-0.25))=1.0` ✓.
- [x] 12. Pełna funkcja `dynamics()`: grawitacja + ciąg + zużycie masy (bez
      oporu powietrza). Zweryfikowana w konsoli: zero-thrust == free-fall,
      hover test: przyspieszenie ~0, mass_rate = -83.33 kg/s ✓.
- [x] 13. Integrator Euler (najprostszy, do szybkiej weryfikacji).
      Zweryfikowany w konsoli: swobodny spadek, 10 kroków po dt=0.1s.
- [x] 14. Ręczny skrypt: swobodny spadek, wypisywanie wysokości — porównanie z
      ręcznym rachunkiem. vz zgodne idealnie (-9.80665), z zawyżone o ~0.49 m
      (znany, oczekiwany błąd metody Eulera) ✓.
- [x] 15. Ręczny skrypt: lot pionowy ze stałym ciągiem — porównanie z ręcznym
      rachunkiem. Euler zgodny z ręcznym rachunkiem (z, vz, m) do zaokrąglenia
      float; m idealnie zgodne (brak błędu Eulera dla masy, jak oczekiwano) ✓.
- [x] 16. Pierwsze testy pytest (`test_dynamics.py`): przyspieszenie w swobodnym
      spadku, zachowanie masy przy zerowym ciągu. 2 passed ✓. Poprawiono
      drugi test: `== 0.0` zamiast `pytest.approx(0.0)` (approx maskowałby
      prawdziwy błąd, bo 0.0/x jest zawsze dokładnie zerem).
- [x] 17. Integrator RK4 (`integrators.py`), osobno od Eulera. Zweryfikowany
      w konsoli: swobodny spadek 1s, z i vz zgodne z dokładną formułą
      PRAKTYCZNIE idealnie (w przeciwieństwie do błędu Eulera ~0.49 m).
      Poprawiono błąd transkrypcji (`k1 + 2 + k2` zamiast `k1 + 2*k2`).
- [x] 18. Test porównujący RK4 vs Euler na swobodnym spadku (dokładność).
      1 passed - błąd RK4 ponad 1000x mniejszy niż błąd Eulera ✓.
- [x] 19. Detekcja kontaktu z ziemią (`z <= 0` → stop symulacji).
      Zweryfikowana w konsoli: swobodny spadek z 50 m, dt=0.01.
      321 zarejestrowanych stanów, final time ≈ 3.20 s (zgodne z dokładnym
      czasem spadku 3.1933 s + jeden krok "przeskoku" przez ziemię),
      final z ≈ -0.21 m (mały ujemny przeskok, oczekiwany przy tym dt) ✓.
- [x] 20. Ograniczenia ciągu i kąta odchylenia (`actuators.py`).
      Zweryfikowana w konsoli: wild control (999999, 5, -5) przycięty do
      (400000, 0.349.., -0.349..), legalny control (200000, 0.1, -0.1)
      wraca BEZ ZMIAN ✓.
- [x] 21. Pierwsze wykresy: wysokość/prędkość/masa w czasie dla ustalonego
      profilu ciągu. Zweryfikowane wizualnie (`scripts/plot_profile.py`):
      wysokość gładko spada 500→0 w ~25 s, vz coraz bardziej ujemne
      (nigdy nie zwalnia - zbyt słaba tego ciągu, jak przewidziano),
      masa idealnie liniowa 25000→~23300 kg ✓.
- [x] 22. Pierwszy wykres trajektorii 3D (matplotlib) dla ręcznie zadanego
      profilu ciągu z komponentem bocznym. Zweryfikowany wizualnie
      (`plot_3d_trajectory()`): trajektoria od (0,0,800) do lądowania
      z wyraźnym znoszeniem w x i y, zgodnie z przewidywaniem (kierunek
      ciągu stały => trajektoria prawie idealnie prosta w przestrzeni,
      tylko siła się zmienia w czasie, nie kierunek) ✓.

*Punkt kontrolny Fazy B: symulator fizyczny działa i jest przetestowany, bez
żadnego regulatora.* ✅ ZALICZONY

## Faza C — Regulator bazowy PID

- [x] 23. Definicja celu (lądowisko, zerowa prędkość) w `reference.py`.
      Zweryfikowana w konsoli: `target.position = [0,0,0]`,
      `target.velocity = [0,0,0]` ✓.
- [x] 24. Prosty PID na prędkość pionową (`controllers/pid.py`). Zweryfikowany
      w konsoli: 3x ta sama error=5.0 → 10.25, 10.5, 10.75 (zgodne z ręcznym
      rachunkiem, narastanie o 0.25 dzięki członowi I) ✓.
- [x] 25. Test PID w zamkniętej pętli — tylko ruch pionowy, ręczne dostrojenie.
      Po drodze znaleziony i naprawiony realny bug: brak zatrzymania
      symulacji przy wyczerpaniu paliwa (`mass <= dry_mass`) powodował,
      że masa schodziła w głęboki minus, a dzielenie przez ujemną masę
      w `dynamics()` dawało fizycznie absurdalne wyniki (vz=-7053 m/s).
      Po poprawce i kilku iteracjach (kp/ki/kd): finalnie kp=1500,
      ki=50, kd=800, start z vz=-50 m/s na 500 m → lądowanie po 18.6 s,
      touchdown vz=-8.06 m/s, mass=23164 kg (paliwo z zapasem). Nie jest
      to jeszcze "miękkie" lądowanie (cel z planu: ≤1 m/s), ale pętla
      zamknięta działa stabilnie, bez rozbiegania ✓. Dalsze dostrojenie
      w kolejnych krokach.
- [x] 26. Rozszerzenie PID na pozycję poziomą (x, y) — `pid_x`/`pid_y` na błąd
      pozycji (kp=500, kd=2000 każdy), ciąg wciąż z `pid_vz`, `alpha`/`beta`
      z małokątowego przybliżenia `desired_force / thrust`.
- [x] 27. Pętla symulacji w zamkniętym obiegu (`simulate_pid` w `simulation.py`):
      stan → trzy PID → fizyka. Po drodze znaleziony i naprawiony realny
      bug podczas testowania (nie literówka transkrypcji, ale logiczny błąd):
      `desired_fy` liczone przez `pid_x.compute(...)` zamiast `pid_y.compute(...)`
      — przy starcie z `y=0` błąd był niewidoczny (błąd y = 0 od początku),
      ujawnił się dopiero po teście ze startem `x=100, y=50`. Po poprawce:
      start (x=100, y=50, z=500, vz=-50) → lądowanie po 17.85 s,
      touchdown x=-27.3 m, y=-13.7 m (obie osie z wyraźnym przeregulowaniem/
      overshoot, symetrycznie — te same wzmocnienia), vz=-9.59 m/s (wciąż
      nie "miękkie"), masa=23228 kg (paliwo z zapasem). Pętla zamknięta
      działa stabilnie na obu osiach, bez rozbiegania ✓. Dalsze dostrojenie
      (przeregulowanie x/y, zbyt duże vz przy dotknięciu) odłożone na
      kolejne kroki/fazy.
- [x] 28. Pierwsza wersja `metrics.py`: błąd lądowania, prędkość przyziemienia,
      zużycie paliwa. Trzy funkcje (`landing_position_error`,
      `landing_speed`, `fuel_used`) + wrapper `landing_summary`. Po drodze
      drobna poprawka transkrypcji: `fuel_used` zwracało `np.float64` bez
      `float(...)` (niezgodne z pozostałymi funkcjami). Zweryfikowane na
      scenariuszu z kroku 27 (x=100, y=50, z=500, vz=-50): position_error_m
      ≈30.58 m, touchdown_speed_mps ≈10.83 m/s (więcej niż |vz|=9.59,
      poprawnie liczy też vx/vy), fuel_used_kg ≈1772.47 kg, flight_time_s
      ≈17.85 s — wszystko zgodne z ręcznym oszacowaniem ✓.
- [x] 29. Wykres i ocena pierwszego pełnego lądowania z PID (3D + przebiegi
      czasowe) — `plot_full_pid_landing()` w `scripts/plot_profile.py`,
      ten sam scenariusz co kroki 27/28 (x=100, y=50, z=500, vz=-50).
      Zweryfikowane wizualnie: wysokość gładko 500→0, x i y schodzą od
      100/50, przecinają zero ok. t≈13.5 s i kontynuują w minus
      (przeregulowanie widoczne na wykresie), vz rośnie z -50 do ok. -9.5;
      na wykresie 3D trajektoria mija czarny krzyżyk (cel) i ląduje w
      czerwonym punkcie za nim. Wydrukowany `landing_summary` idealnie
      zgodny z krokiem 28 (flight_time_s=17.85, position_error_m=30.58,
      touchdown_speed_mps=10.83, fuel_used_kg=1772.47) — potwierdza, że
      wykres pokazuje ten sam, już zweryfikowany lot ✓.

*Punkt kontrolny Fazy C: PID samodzielnie prowadzi rakietę do (niedoskonałego)
lądowania od początku do końca.* ✅ ZALICZONY (przeregulowanie x/y i zbyt duże
vz przy dotknięciu to znane ograniczenia tego baseline'u, do porównania z MPC
w Fazie D/E)

## Faza D — Przejście na MPC (CasADi)

- [x] 30. Symboliczna wersja dynamiki w CasADi (osobna implementacja, nie import
      z `dynamics.py`) — `casadi_dynamics()` w nowym `controllers/mpc.py`,
      przepisana niezależnie (`ca.sin`/`ca.cos`/`ca.vertcat` zamiast
      `np.sin`/`np.cos`/`np.concatenate`), żeby model MPC i model symulatora
      nie współdzieliły tego samego kodu (ważne pod kątem eksperymentu 45 —
      niezgodność modelu). Zweryfikowane w konsoli przez `ca.Function`:
      hover (thrust=mass*g, alpha=beta=0) → przyspieszenie [0,0,0],
      mass_rate=-83.33 kg/s, zgodne z `dynamics()` do pełnej precyzji;
      dwa dodatkowe przypadki z nachyloną tą samą formułą (różne
      thrust/alpha/beta) — wyniki `casadi_dynamics` i `dynamics` identyczne
      w każdym z nich ✓.
- [x] 31. Dyskretyzacja RK4 w CasADi (`casadi_rk4_step()` w `controllers/mpc.py`,
      osobna implementacja integratora od `rk4_step()` w `integrators.py`,
      wywołuje `casadi_dynamics` niezależnie od `rk4_step`). Zweryfikowane
      przez `ca.Function`: hover (dt=0.1) i naklon thrust (dt=0.5) —
      wyniki `casadi_rk4_step` i `rk4_step` identyczne do pełnej precyzji
      floatów w obu przypadkach ✓.
- [x] 32. Funkcja kosztu jako wyrażenia CasADi (błąd pozycji, prędkości,
      sterowania, Δu): `stage_cost()` i `terminal_cost()` w `controllers/mpc.py`.
      Zweryfikowane ręcznym przeliczeniem (`scripts/steps/check_step32.py`):
      `stage_cost` ≈ 50230.25, `terminal_cost` = 61.8 — zgodne do pełnej
      precyzji floatów ✓.
- [x] 33. Budowa NLP: zmienne decyzyjne (stan+sterowanie na horyzoncie),
      ograniczenia dynamiki: `build_mpc_nlp()` w `controllers/mpc.py` (CasADi
      `Opti`, `X` 7×(N+1), `U` 3×N, ograniczenia `X[:,k+1] == casadi_rk4_step(...)`).
      Zweryfikowane (`scripts/steps/check_step33.py`): zadanie z w pełni
      przypiętymi zmiennymi (start + stałe sterowanie "hover") rozwiązane przez
      IPOPT, trajektoria identyczna z ręcznym łańcuchem `casadi_rk4_step` —
      max różnica 0.0 ✓.
- [x] 34. Ograniczenia: ciąg min/max, kąt odchylenia, wysokość ≥ 0, masa ≥ masa
      własna: `add_state_and_actuator_constraints()` w `controllers/mpc.py`
      (`opti.bounded(...)` na U, `X[2,:] >= 0`, `X[6,:] >= dry_mass`).
      Zweryfikowane (`scripts/steps/check_step34.py`, 4 testy): wymuszone
      maksymalizowanie ciągu/alpha zatrzymuje się dokładnie na limicie
      (400000 N, 0.349066 rad); scenariusze wymuszające przejście przez
      ziemię i spalenie paliwa poniżej masy własnej poprawnie zgłaszane
      przez IPOPT jako INFEASIBLE ✓.
- [x] 35. Rozwiązanie jednego NLP w pętli otwartej (bez MPC jeszcze) — podgląd
      trajektorii: `solve_open_loop_trajectory()` w `controllers/mpc.py`,
      łączy `build_mpc_nlp` + `add_state_and_actuator_constraints` +
      `stage_cost`/`terminal_cost` + brakujący warunek początkowy `X[:,0]==x0`.
      Zweryfikowane (`scripts/steps/check_step35.py`, scenariusz x=100,y=50,
      z=500,vz=-50, N=30, dt=0.1): IPOPT znajduje rozwiązanie optymalne,
      wszystkie ograniczenia (ciąg, kąty, wysokość, masa) respektowane ✓.
      Ważna obserwacja (opisana też w `thesis/rozdzial_07_mpc.md`, p. 7.4):
      przy domyślnych, nieskalibrowanych wagach (`Qr=Qv=1`) regulator NIE
      hamuje (`vz` -50→-63 m/s) — kwadrat błędu pozycji (dziesiątki tysięcy)
      dominuje nad kwadratem błędu prędkości (tysiące), więc funkcja kosztu
      nagradza szybsze opadanie. Nie jest to błąd implementacji — to dowód
      na potrzebę kalibracji wag w kroku 47.
- [x] 36. Pętla MPC z przesuwanym horyzontem: w każdym kroku rozwiąż NLP od
      aktualnego stanu, zastosuj pierwsze sterowanie, zasymuluj krok, powtórz:
      `simulate_mpc()` w `controllers/mpc.py`, wywołuje (zaktualizowane)
      `solve_open_loop_trajectory()` co krok, stosuje tylko `U_opt[:,0]`
      przez `rk4_step()`/`clamp_control()` (niezależne od `casadi_rk4_step`,
      p. rozdział 3.5). Zweryfikowane (`scripts/steps/check_step36.py`,
      5 kroków rzeczywistych): wektor sterowania zmienia się między krokami
      (plan jest faktycznie liczony od nowa, nie cache'owany) ✓. Bez
      ciepłego startu (krok 37) — ~0,2 s/krok, pełny lot odłożony do kroku 39.
- [x] 37. Ciepły start (warm-start) z poprzedniego rozwiązania: `simulate_mpc()`
      przekazuje własne rozwiązanie (`X_opt`, `U_opt`), PRZESUNIĘTE o jeden
      krok (`np.hstack([X_opt[:,1:], X_opt[:,-1:]])`), jako punkt startowy
      (`opti.set_initial`) dla kolejnego rozwiązania. Zweryfikowane
      (`scripts/steps/check_step37.py`, 8 kroków, ten sam scenariusz):
      liczba iteracji IPOPT identyczna na kroku 0 (192 vs 192 — brak
      wcześniejszego rozwiązania w obu przypadkach), a od kroku 1 drastycznie
      mniejsza z ciepłym startem (suma 92 vs 349 iteracji na krokach 1-7);
      końcowe stany niemal identyczne (różnica ≈0.39, w granicach różnych
      lokalnych optimów zadania nieliniowego) ✓.
- [x] 38. Obsługa niepowodzenia solvera (logowanie, fallback): `simulate_mpc()`
      łapie `RuntimeError` z `opti.solve()`, loguje ostrzeżenie
      (`logger.warning`) i stosuje bezpieczne sterowanie zastępcze —
      ostatnio zastosowane `u_prev`, a przy braku `u_prev` (pierwszy krok)
      sterowanie "zawisu" (ciąg = masa·g, brak nachylenia). Zweryfikowane
      (`scripts/steps/check_step38.py`, 2 testy): scenariusz normalny — 0
      niepowodzeń; scenariusz specjalnie niewykonalny od startu (ta sama
      sztuczka co test 3 w kroku 34) — solver poprawnie zgłasza błąd,
      ostrzeżenie zalogowane, zastosowane sterowanie zastępcze = dokładnie
      `initial_mass * g` (245166.25 N), symulacja NIE przerywa się błędem ✓.
- [x] 39. Pierwsze pełne nominalne lądowanie z MPC + wykresy: `plot_full_mpc_landing()`
      w `scripts/plot_profile.py` (kod "glue"/wizualizacja), uruchamia
      `simulate_mpc()` (kroki 36-38) do pełnego lądowania, ten sam
      scenariusz startowy co PID (x=100,y=50,z=500,vz=-50), rysuje
      trajektorię 3D + przebiegi czasowe + `landing_summary`.
      Zweryfikowane (uruchomione przez użytkownika, sprawdzone wizualnie
      i liczbowo): symulacja kończy się bez błędu (dzięki fallbackowi z
      kroku 38), ale lądowanie NIE jest miękkie — flight_time=8.3s,
      position_error≈57.39m, touchdown_speed≈**49.39 m/s** (zderzenie,
      nie lądowanie; gorzej niż baseline PID 10.8 m/s), fuel_used≈723.9kg;
      fallback solvera użyty na 30/83 kroków rzeczywistych (ostatnia faza
      lotu), średnio ~10.2 iteracji IPOPT/krok (dzięki ciepłemu startowi).
      Zgodne z oczekiwaniem z kroku 35/36: `vz` najpierw PRZYSPIESZA
      (-50→-72 m/s, dominacja błędu pozycji), potem zaczyna zwalniać
      (-72→-49 m/s, bo błąd pozycji maleje blisko lądowiska i błąd
      prędkości zaczyna przeważać) — ale ZA PÓŹNO, stąd zderzenie i
      niewykonalność solvera pod koniec. Potwierdza (teraz na całym
      locie, nie tylko podglądzie) konieczność kalibracji wag w kroku 47
      — opisane też w `thesis/docx/rozdzial_07_mpc.md` §7.10.

*Punkt kontrolny Fazy D: MPC samodzielnie prowadzi rakietę do lądowania w
scenariuszu nominalnym — lądowanie jest NIEUDANE/NIEMIĘKKIE do czasu
kalibracji wag (krok 47), ale cała pętla (NLP → ograniczenia → warm-start →
fallback → wykresy) działa od startu do końca bez błędów.* ✅ ZALICZONY
(z opisanym wyżej zastrzeżeniem co do jakości lądowania)

## Faza E — Eksperymenty i odporność

- [x] 40. Standaryzacja scenariuszy startowych i zbierania metryk dla PID i MPC:
      `experiments/runners.py` — `nominal_scenario()` (jeden, współdzielony
      scenariusz startowy, zamiast ręcznego wpisywania tych samych 7 liczb
      w każdym skrypcie), `run_pid()`/`run_mpc()` (ten sam format wyniku —
      słownik `landing_summary` + etykieta `controller` — dla obu
      regulatorów, gotowe do zestawienia w tabeli w kroku 42).
      Zweryfikowane (`scripts/steps/check_step40.py`): obie funkcje
      odtwarzają DOKŁADNIE już potwierdzone wyniki z kroków 27-29 (PID) i
      39 (MPC), do pełnej precyzji floatów ✓.
- [x] 41. Migracja parametrów do `configs/*.yaml` (dopiero teraz — łatwe
      przełączanie scenariuszy między eksperymentami): `VehicleParams` i
      `MpcWeights` dostały opcjonalny argument `config_path` (domyślnie
      `None` — zero zmian dla wszystkich istniejących wywołań) oraz metodę
      `_load_from_yaml()`, nadpisującą tylko te pola, które są w pliku YAML.
      Utworzono `configs/vehicle_nominal.yaml` i
      `configs/mpc_weights_default.yaml` (zwierciadła dzisiejszych wartości
      domyślnych). Zweryfikowane (`scripts/steps/check_step41.py`): 14/14
      pól (8 `VehicleParams` + 6 `MpcWeights`) identyczne między wartością
      domyślną i wczytaną z YAML ✓. Po drodze poprawiono kilka błędów
      transkrypcji (podwójne `self` w wywołaniu, brak `config_path=None`,
      brak `import yaml`, literówki w nazwach pól YAML i w ścieżce
      `config/` vs `configs/`).
- [x] 42. Eksperyment A: nominalne porównanie PID vs MPC, tabela wyników:
      `experiment_a()` w `experiments/experiment_a.py`, wywołuje
      `run_pid()`/`run_mpc()` (krok 40) na `nominal_scenario()` i drukuje
      tabelę porównawczą. Zweryfikowane (`scripts/steps/check_step42.py`):
      wszystkie liczby identyczne z już potwierdzonymi w krokach 40-41.
      Wynik: PID wygrywa na dziś pod każdym względem oprócz paliwa
      (błąd pozycji 30,58 vs 57,39 m; prędkość przyziemienia 10,83 vs
      **49,39 m/s**; paliwo 1772 vs 724 kg) — uczciwy punkt startowy PRZED
      kalibracją wag MPC (krok 47), nie ostateczny wniosek "MPC gorszy".
- [x] 43. Dodanie wiatru (`environment.py`: klasa `Wind`, stałe przyspieszenie
      zakłócające — NIE prawdziwy opór aerodynamiczny, patrz uproszczenie w
      dokumentacji modułu) i powtórzenie eksperymentu: `experiment_a_wind()`
      w `experiments/experiment_a.py`. Wiatr podłączony WYŁĄCZNIE do
      rzeczywistej fizyki (`rk4_step`/`dynamics`), NIE do wewnętrznego modelu
      MPC (`casadi_rk4_step`) — kontroler nie "wie" o wietrze z góry.
      Zweryfikowane: (1) test fizyczny w izolacji (czyste przyspieszenie
      ax=1.0, 1s) — x=0.5, vx=1.0, zgodne z kinematyką dokładnie; (2) po
      poprawce transkrypcji (`Wind.acceleration()` zwracało `ax` na miejscu
      `az` — wiatr omyłkowo dodawał przyspieszenie PIONOWE) wynik dla
      ax=0.3: PID błąd pozycji 30,58→16,32 m (wiatr PRZYPADKOWO kompensuje
      istniejące przeregulowanie PID w -x, nie jest to ogólna "poprawa od
      wiatru"), MPC błąd pozycji 57,39→66,74 m; zużycie paliwa obu
      regulatorów praktycznie niezmienione (czysto boczne zakłócenie) ✓.
- [x] 44. Błąd początkowej prędkości i masy — kolejne warianty eksperymentu C:
      `scenario_with_initial_error()` i `experiment_c_initial_error()` w nowym
      pliku `experiments/experiment_c.py` (osobny plik per literę eksperymentu,
      zamiast dopisywania do `experiment_a.py`). Scenariusz: rakieta faktycznie
      startuje z vz=-60 m/s (10 m/s szybciej niż nominalne -50) i masą mniejszą
      o 500 kg (24500 kg zamiast 25000 kg) — kontroler widzi stan startowy
      POPRAWNIE, błąd jest tylko w samym starcie rakiety, nie w jego percepcji
      (to odróżnia ten eksperyment od wiatru z kroku 43 i niezgodności modelu
      z kroku 45). Zweryfikowane (`scripts/steps/check_step44.py`): (1)
      regresja — PID/MPC na `nominal_scenario()` identyczne z krokami 40-43 ✓;
      (2) sam eksperyment — PID: błąd pozycji 30,58→11,08 m, prędkość
      przyziemienia 10,83→25,01 m/s, paliwo 1772,47→1287,95 kg; MPC: błąd
      pozycji 57,39→56,78 m, prędkość 49,39→54,29 m/s, paliwo 723,94→683,19 kg
      — zgodne z wyliczeniem referencyjnym do pełnej precyzji ✓. Po drodze dwa
      błędy transkrypcji: `state0 += mass_error` zamiast `state0[6] +=
      mass_error` (dodawało -500 do WSZYSTKICH 7 elementów stanu, w tym do
      wysokości z=500→0, stąd pierwsze uruchomienie dało absurdalne ~889 m/s
      przy "lądowaniu"), i odwrócony znak `vz_error=10.0` zamiast `-10.0`
      (rakieta przypadkowo spadała WOLNIEJ, nie szybciej, niż nominalnie).
      Wzorzec (prawdziwy, nie błąd): rakieta zaczynająca szybciej ma MNIEJ
      czasu na cykl bocznego przeregulowania PID (mniejszy błąd pozycji), ale
      TEŻ mniej czasu na wyhamowanie dodatkowej prędkości (znacznie ostrzejsze
      przyziemienie) — rzeczywisty trade-off, nie niekonsekwencja.
- [x] 45. Niezgodność modelu MPC vs "prawdziwego" symulatora (inny ciąg/Isp):
      `simulate_mpc()` (`controllers/mpc.py`) i `run_mpc()` (`experiments/
      runners.py`) dostały opcjonalny argument `real_params` (domyślnie
      `None` → równy `params`, zero zmian w istniejących wywołaniach) —
      `params` to teraz WYŁĄCZNIE to, w co wierzy NLP MPC przy planowaniu
      (`solve_open_loop_trajectory`), `real_params` to rzeczywista fizyka
      (`rk4_step`, `clamp_control`, próg `dry_mass`) — zgodnie z zasadą
      rozdzielenia modelu MPC od symulatora (rozdział 3.5/6.2). Nowa
      funkcja `experiment_a_model_mismatch()` w `experiments/experiment_a.py`
      (kolejny wariant Eksperymentu A, jak wiatr w kroku 43, nie osobny
      eksperyment literowy): rzeczywisty silnik o 10% słabszy (360 kN
      zamiast 400 kN) i o 10% mniej efektywny (Isp=270s zamiast 300s) niż
      zakłada model MPC. Zweryfikowane (`scripts/steps/check_step45.py`):
      wynik użytkownika DOKŁADNIE zgodny z wyliczeniem referencyjnym — PID
      (na rzeczywistym, słabszym silniku): błąd pozycji 31,05 m, prędkość
      przyziemienia 10,54 m/s, paliwo 1972,33 kg; MPC (niezgodność modelu):
      błąd pozycji 58,94 m, prędkość przyziemienia 54,29→**55,14 m/s**,
      paliwo 739,89 kg ✓. Wzorzec (prawdziwy, nie błąd): PID ledwo się
      zmienia (30,58→31,05 m; 10,83→10,54 m/s) — nie ma modelu silnika, o
      którym mógłby się mylić, tylko reaguje na bieżącą fizykę; jego
      zużycie paliwa jednak rośnie (+200 kg) czysto z powodu gorszego Isp.
      MPC pogarsza się szczególnie na prędkości przyziemienia (+11,6%) —
      planuje hamowanie zakładając do 400 kN, a rzeczywisty silnik ucina
      do 360 kN akurat w fazie agresywnego hamowania, więc rzeczywiste
      wyhamowanie nie dogania planu — podręcznikowy efekt niezgodności
      modelu z rzeczywistością (plant-model mismatch).
- [x] 46. Eksperyment B: siatka warunków początkowych, mapa sukces/porażka.
      Nowy plik `experiments/experiment_b.py` (`_state0_for()`,
      `_meets_soft_landing_bar()`, `run_initial_condition_grid()`,
      `plot_success_failure_map()`, `experiment_b_grid_map()`), uruchomiony
      jako `scripts/steps/check_step46.py` — siatka 4×4 = 16 punktów
      (`r0 ∈ {10, 75, 150, 200} m`, `vz0 ∈ {-30, -45, -60, -80} m/s`,
      `r0=0` celowo wykluczone — degeneracja numeryczna NLP, nie prawdziwa
      niewykonalność, opisana w komentarzach kodu), każdy punkt uruchomiony
      OSOBNO dla PID i dla MPC (konfiguracja z kroku 47: `N=240, dt=0.1,
      shrink_horizon_to=10, eps_r=2.0, eps_v=0.15`), łącznie 32 pełne
      zamknięte loty. Cały przebieg zajął ~7379 s (~123 min, ~2 h) —
      zgodnie z wcześniejszym oszacowaniem "godziny, nie minuty".

      **Wynik PID: 0/16 (0%) spełnia próg §8.1.** PID NIE SPEŁNIA
      kryterium miękkiego lądowania w ANI JEDNYM z 16 testowanych
      warunków początkowych — prędkość przyziemienia zawsze znacznie
      przekracza próg 1 m/s (od 4,59 do 52,86 m/s), niezależnie od
      odległości bocznej czy prędkości opadania. Błąd pozycji bywa
      przypadkowo mały (np. 1,28 m przy r0=10/vz0=-60) — ten sam efekt
      "przypadkowego złapania w cyklu przeregulowania" co w kroku 44 —
      ale prędkość przyziemienia (prawdziwy wskaźnik bezpieczeństwa) i
      tak dyskwalifikuje ten punkt (22,97 m/s).

      **Wynik MPC: 7/16 (44%) spełnia próg §8.1** — sukces SILNIE
      SKONCENTROWANY blisko lądowiska: wszystkie 4 punkty przy r0=10 m
      spełniają próg niezależnie od prędkości opadania (-30 do -80 m/s).
      Przy r0=75 m sukces częściowy (2/4: -45 i -60 m/s; -30 m/s pada o
      włos, błąd pozycji 2,003 m vs próg 2,0 m; -80 m/s zawodzi wyraźnie,
      6,50 m / 2,86 m/s). Przy r0=150 m udaje się tylko najwolniejszy
      przypadek -30 m/s (1/4). Przy r0=200 m — ŻADEN punkt się nie udaje
      (0/4), choć najwolniejszy przypadek jest bliski (błąd pozycji
      0,92 m w porządku, prędkość 1,30 m/s tuż nad progiem 1,0 m/s).

      **Odpowiedź na otwarte pytanie z kroku 47/rozdziału 8.1: NIE** —
      konfiguracja `N_total=240`/`eps_v=0,15`, dobrana dla JEDNEGO
      scenariusza nominalnego (r0≈112 m, vz0=-50 m/s), NIE uogólnia się
      jednolicie na całą siatkę. Generalizuje się dobrze blisko
      lądowiska, degraduje się z odległością boczną, zwłaszcza w
      kombinacji z dużą prędkością opadania. Ważna korekta wcześniejszej
      interpretacji: jednorazowa próba wykonalności NLP w pętli OTWARTEJ
      (jedno rozwiązanie od stanu startowego) dla najtrudniejszego rogu
      (r0=200, vz0=-80) wcześniej wyszła "wykonalna" (11,6 s) i została
      błędnie odczytana jako dowód uogólnienia — wykonalność JEDNEGO
      rozwiązania od t=0 NIE gwarantuje, że pętla MPC z przesuwanym
      horyzontem (wielokrotne ponowne rozwiązywanie w czasie
      rzeczywistym, z dryfem między kolejnymi rozwiązaniami) faktycznie
      dowiezie rakietę do progu — ten właśnie punkt w zamkniętej pętli
      zawodzi najbardziej dramatycznie (błąd pozycji 71,06 m, prędkość
      14,72 m/s). Jedyne prawdziwe niepowodzenie solvera w całej siatce
      (1 z kilkuset kroków rzeczywistych łącznie) wystąpiło właśnie w
      trudnym rogu — r0=150/vz0=-80, krok 40 realny, INFEASIBLE,
      zastosowany fallback, wynik mocno zdegradowany (34,13 m / 9,10 m/s).

      Pełna tabela wyników (wszystkie 16 punktów × 2 regulatory) w
      `thesis/docx/rozdzial_09_10_11_dodatki_szkielet.md` §9.2, wykres
      mapy sukces/porażka zapisany jako `experiment_b_map.png`.

      Drobna uwaga (nie blokująca): zapisany plik mapy ma literówkę w
      nazwie u użytkownika (`expreriment_b_map.png` zamiast
      `experiment_b_map.png`) — kosmetyczne.
- [x] 47. Eksperyment D: sweep parametrów MPC (horyzont, wagi, częstotliwość
      sterowania) + rozwiązanie strukturalne. **ZWERYFIKOWANE W GŁÓWNYM
      KODZIE PROJEKTU, CZĘŚĆ 1 I CZĘŚĆ 2** (`check_step47_part1.py`,
      `check_step47_part2.py`) ✅.

      **Część 1 (sweep wag/horyzontu/kąta, scenariusz nominalny):** z
      5 parametrów z planu pracy żaden nie poprawia realnie prędkości
      przyziemienia (pozostaje 45-68 m/s - zderzenie); `Qv` (poza listą
      z planu) jest jedyną realną dźwignią - `Qv=50` daje PRAWDZIWE
      lądowanie przy 19,06 m/s (z 49,39 m/s), kosztem gorszej pozycji
      (57,39→78,98 m) i więcej paliwa (724→1188 kg). Dalsze zwiększanie
      `Qv` (80, 100) albo `N`/`dt` NIE poprawia dalej - przechodzi w
      ARTEFAKT: regulator "zawisa" blisko ziemi i zużywa CAŁE paliwo
      (3000 kg) nie docierając do lądowiska (stąd potrzeba pola `landed`
      powyżej). Zweryfikowane: wynik w głównym kodzie 18/18 wierszy
      identyczny z prototypem co do 2 miejsc po przecinku ✓.

      **Część 2 (rozwiązanie strukturalne - twarde ograniczenie końcowe
      + horyzont ściągany, zamiast dalszego doboru wag):** wagi
      `MpcWeights()` NIEZMIENIONE względem placeholderów z kroku 32.
      Wynik na scenariuszu nominalnym (`check_step47_part2.py`): błąd
      pozycji **0,7724 m** (próg §8.1: ≤2 m) ✓, prędkość przyziemienia
      **0,9526 m/s** (próg: ≤1 m/s) ✓, paliwo 1897,99 kg (budżet 3000 kg),
      **0 niepowodzeń solvera**. Pierwsza konfiguracja w całym projekcie
      (kroki 36-47) faktycznie spełniająca kryterium miękkiego lądowania
      z rozdziału 8.1 - i jedyna bez ani jednego niepowodzenia solvera.
      Mechanizm (dlaczego same wagi nie wystarczały, dlaczego to
      rozwiązuje problem) w pełni opisany w `thesis/docx/rozdzial_07_mpc.md`
      §7.11 - dokładnie odpowiada ostrzeżeniu z `plan_original.md` §3.1
      (ok. linii 225-228) o konieczności twardych ograniczeń końcowych,
      nie tylko wag kosztu. Po drodze DWA błędy transkrypcji w
      `controllers/mpc.py`: (1) `ca.sumsqr(pos_err_N <= eps_r**2)` -
      porównanie `<=` omyłkowo WEWNĄTRZ `sumsqr(...)` zamiast na jego
      wyniku (poprawnie: `ca.sumsqr(pos_err_N) <= eps_r**2`); (2) literówka
      `shrink_hozizon_to` (brak drugiego "r") zadeklarowana JAKO OSOBNY
      parametr obok poprawnie nazwanego `shrink_horizon_to` - ciało funkcji
      czytało tylko literówkę (zawsze `None`), więc horyzont NIGDY się nie
      ściągał, mimo że `run_mpc()` poprawnie przekazywał `shrink_horizon_to=10`.
      Dodatkowo usunięto nieużywany, efekt-uboczny-generujący import
      `from scripts.steps.check_step32 import weights` z `runners.py` i
      `experiment_d.py` (odpowiadał za niechciane `stage_cost .../
      terminal_cost: ...` na początku każdego uruchomienia).

      **Decyzja dla kroków 46/48 i dalej:** ta konfiguracja zastępuje
      placeholdery z kroku 32 I samo "Qv=50" jako zalecane MPC dla
      wszystkich dalszych eksperymentów: `run_mpc(..., N=240, dt=0.1,
      shrink_horizon_to=10, eps_r=2.0, eps_v=0.15)`. Otwarte pytanie o
      uogólnienie na całą siatkę warunków początkowych — ODPOWIEDZIANE
      empirycznie w kroku 46 (NIE uogólnia się jednolicie, p. krok 46).
- [x] 48. Eksperyment E: Monte Carlo (ziarno RNG zapisane), statystyki i wykresy.
      Nowy plik `experiments/experiment_e.py` (`_random_trial_inputs()`,
      `_meets_soft_landing_bar()`, `run_monte_carlo_trials()`,
      `print_mc_stats()`, `plot_mc_scatter()`, `experiment_e_monte_carlo()`),
      uruchomiony jako `scripts/steps/check_step48.py` — 20 losowych prób
      (ziarno `SEED=48`, zapisane w kodzie dla powtarzalności), każda z
      losowym `r0 ∈ [10, 200] m`, losowym kątem kierunku (pełny okrąg, nie
      stały stosunek jak w kroku 46), losowym `vz0 ∈ [-80, -30] m/s`, ORAZ
      losowym błędem silnika (`thrust_frac`, `isp_frac` ∈ [0,9, 1,1]) —
      spełnia wymaganie planu "losowe stany początkowe I parametry
      modelu". PID lata na rzeczywistym (błędnym) silniku bezpośrednio,
      MPC planuje na nominalnym modelu, ale fizyka jest rzeczywista
      (`real_params`) — ten sam wzorzec co krok 45. 20 prób zamiast
      100-300 z planu — uzasadnienie: jedna próba MPC w zamkniętej pętli
      zajmuje średnio ~1117 s (zmierzone w kroku 46/48), 100-300 prób
      zajęłoby 13-38+ godzin; 20 prób to świadomy, udokumentowany
      kompromis (decyzja użytkownika). Całość zajęła **22 342,6 s
      (~6,21 h)**, zgodnie z poprawioną (nie pierwotną) oceną czasu.

      **Wynik PID: 0/20 (0%) spełnia próg §8.1** — ponownie, jak w kroku
      46, PID nigdy nie ląduje miękko, niezależnie od warunków. Mediana
      błędu pozycji 29,40 m (95. percentyl 99,28 m), mediana prędkości
      przyziemienia 23,61 m/s (95. percentyl 43,57 m/s).

      **Wynik MPC: 3/20 (15%) spełnia próg §8.1** (próby 0, 10, 13 —
      wszystkie albo bardzo blisko lądowiska, albo z KORZYSTNYM błędem
      silnika, czyli silnik w rzeczywistości silniejszy/wydajniejszy niż
      zakłada model MPC). Pozostałe 17/20 porażek rozkładają się na TRZY
      różne mechanizmy:

      - **9/20 (45%) — artefakt wyczerpania paliwa blisko ziemi**
        (prędkość przyziemienia ≈0,015-0,018 m/s, `fails≈9-10`,
        `landed=False`) — NAJCZĘSTSZA przyczyna porażki MPC w tym
        eksperymencie, częstsza niż prawdziwe zderzenia. Sprawdzono
        korelację z błędem silnika: WSZYSTKIE 9 prób w tej kategorii
        mają `isp_frac < 1,0` (silnik w rzeczywistości MNIEJ wydajny
        paliwowo niż zakłada model MPC) — i w ogóle WSZYSTKIE 12 prób w
        całej siatce z `isp_frac < 1,0` kończą się tym artefaktem albo
        prawdziwym zderzeniem, ZERO sukcesów. Fizyczne wyjaśnienie:
        `isp` ustala tempo spalania paliwa (`dm/dt = -T/(Isp·g0)`) —
        nadszacowany `isp` w modelu MPC oznacza, że prawdziwa rakieta
        pali paliwo SZYBCIEJ niż plan zakłada, więc paliwo kończy się
        tuż PRZED dotarciem do ziemi: twarde ograniczenie końcowe staje
        się niewykonalne w ściąganym horyzoncie pod koniec lotu,
        regulator wielokrotnie wraca do sterowania zastępczego
        "zawisu" (krok 38), rakieta po prostu wisi i traci paliwo, aż
        skończy się ono NAD lądowiskiem.
      - **4/20 (20%) — prawdziwe zderzenia** (duże błędy, dużo
        niepowodzeń solvera: próby 5, 8, 11, 14) — wszystkie łączą dużą
        prędkość opadania (|vz0| ≥ ~72 m/s) ze słabym silnikiem.
      - **4/20 (20%) — "o włos" (bez niepowodzeń solvera, tylko
        nieznacznie nad progiem): próby 6, 7, 12, 18 — przeważnie
        duże `r0`, zgodnie z wzorcem z kroku 46.
      - **3/20 (15%) — czyste sukcesy** (próby 0, 10, 13).

      **Wniosek (ważny dla rozdziału 9.5/10):** rozwiązanie strukturalne z
      kroku 47 (twarde ograniczenie końcowe + ściągany horyzont) działa
      bardzo dobrze, gdy model MPC zgadza się z rzeczywistością (krok 46,
      0 artefaktów na 16 prób), ale jest SPECYFICZNIE podatne na
      NADSZACOWANIE `isp` w modelu — nie na błąd ciągu, nie na odległość
      startu — bo to właśnie wyczerpanie paliwa, nie geometria, uderza w
      twarde ograniczenie na samym końcu lotu.

      Statystyki czasu obliczeń MPC: mediana 973,2 s, 95. percentyl
      1741,1 s, maksimum 1921,1 s (próba 8). Pełne dane i wykres
      rozrzutu (`experiment_e_scatter.png`) w
      `thesis/docx/rozdzial_09_10_11_dodatki_szkielet.md` §9.5.

      **Uzupełnienie (2026-11-30) — artefakt wyczerpania paliwa
      POTWIERDZONY jako rzeczywiste, odporne ograniczenie, nie błąd
      transkrypcji:** po pierwszym udokumentowaniu powyżej, podjęto
      DWIE kolejne próby naprawy tych samych 9 prób (1,2,3,4,9,15,16,17,19):

      1. *Poprawka slack (miękkie rozluźnienie twardego ograniczenia
         końcowego w `solve_open_loop_trajectory()`):* znaleziono i
         naprawiono prawdziwy błąd transkrypcji — zmienne `slack_r`/
         `slack_v` istniały i były karane w koszcie, ale NIE były
         faktycznie dodane do nierówności ograniczenia (`ca.sumsqr(...)
         <= eps**2` zamiast `... <= eps**2 + slack`), więc "rozluźnienie"
         nie miało żadnego efektu. Po poprawce: te same 9 prób, `fails`
         spadło z 9-10 do stabilnych 8, ale ogólny wynik (3/20 sukces,
         te same 9 prób w artefakcie) się NIE zmienił.
      2. *Izolacja procesów (krok 48b — `ProcessPoolExecutor`, każda z
         20 prób w swoim świeżym procesie systemowym, zamiast jednej
         po drugiej w jednym długo działającym procesie Python):*
         zmotywowane obserwacją, że próba 4 odtworzona w pełnej izolacji
         (świeży proces, te same dane wejściowe) rozwiązywała się
         bezbłędnie — co wskazywałoby na degradację numeryczną solvera
         po wielu ciężkich rozwiązaniach pod rząd, nie na prawdziwą
         niewykonalność. Po wdrożeniu (i naprawieniu przy tym braku
         `if __name__ == "__main__":` w `check_step48.py`, wymaganego
         na macOS przy starcie procesów metodą "spawn"): wynik
         PONOWNIE identyczny — te same 9 prób, te samo `fails=8`,
         ten sam sukces 3/20 (15%). Hipoteza "degradacji procesu"
         ODRZUCONA; wcześniejszy "czysty" wynik próby 4 w izolacji był
         najpewniej artefaktem niedokładnego odtworzenia wejściowych
         liczb (odczytanych z zepsutego/skróconego wydruku), nie
         dowodem na zależność od procesu.

      **Wniosek (zastępuje wcześniejszy, bardziej niepewny wniosek
      powyżej):** artefakt wyczerpania paliwa jest POWTARZALNYM,
      strukturalnym ograniczeniem rozwiązania z kroku 47, nie błędem w
      kodzie ani fluktuacją numeryczną — dwie niezależne, różne
      poprawki (rozluźnienie ograniczenia końcowego, izolacja procesów)
      nie zmieniły wyniku. Mechanizm pozostaje taki, jak opisano wyżej:
      pod koniec ściąganego horyzontu, przy `isp_frac<1,0`, dokładny
      solver wielokrotnie nie znajduje rozwiązania, włącza się
      sterowanie zastępcze "zawisu", rakieta zawisa tuż nad lądowiskiem
      i wyczerpuje paliwo. Traktowane dalej jako udokumentowane
      ograniczenie odporności (do rozdziału 9.4/10.3 — możliwe
      rozszerzenie: margines bezpieczeństwa paliwa lub miększe przejście
      przy niewykonalności ograniczenia końcowego), nie jako otwarty
      problem do dalszego "łatania".
- [x] 49. (Jeśli czas pozwoli) opór aerodynamiczny. Nowa funkcja
      `experiment_f_drag()` (`experiments/experiment_f.py`) — opór
      powietrza (`environment.py`, proporcjonalny do kwadratu prędkości,
      stały — bez zależności od wysokości, znane uproszczenie, p.
      `docs/assumptions.md`) podłączony WYŁĄCZNIE do rzeczywistej fizyki
      (`rk4_step`), NIGDY do wewnętrznego modelu MPC (`casadi_rk4_step`/
      `solve_open_loop_trajectory`) — ten sam wzorzec rozdzielenia
      modelu od rzeczywistości co wiatr (krok 43) i niezgodność silnika
      (krok 45). Scenariusz: konfiguracja z kroku 47
      (`N=240, dt=0,1, shrink_horizon_to=10, eps_r=2,0, eps_v=0,15`),
      wagi niezmienione, scenariusz nominalny.

      **Wynik: MPC z oporem powietrza WCIĄŻ spełnia próg §8.1** — błąd
      pozycji ≈0,91 m (vs 0,77 m bez oporu, próg ≤2 m) ✓, prędkość
      przyziemienia ≈0,82 m/s (vs 0,95 m/s bez oporu — LEPIEJ, próg
      ≤1 m/s) ✓. Mechanizm: opór powietrza zawsze przeciwdziała
      prędkości, więc dodaje rzeczywistej rakiecie dodatkowe,
      niezaplanowane przez model MPC hamowanie pionowe — stąd nieco
      LEPSZA (niższa) prędkość przyziemienia niż bez oporu; kosztem
      nieco gorszej celności poziomej (opór przeciwdziała też korekcie
      bocznej), ale wciąż daleko w granicach progu.

      **Wniosek — kontrast z krokiem 48:** rozwiązanie strukturalne z
      kroku 47 jest odporne na NIEZAMODELOWANY opór aerodynamiczny
      (w przeciwieństwie do niezgodności `isp`, krok 48, która ten
      sam mechanizm "twardego ograniczenia końcowego" łamie). Różnica:
      opór pomaga hamować (bezpieczniejsze lądowanie), podczas gdy
      nadszacowany `isp` przyspiesza wyczerpanie paliwa (niebezpieczne
      zawisanie) — oba są "niezgodnością modelu", ale o przeciwnych
      skutkach dla tego konkretnego trybu porażki.
- [x] 50. (Jeśli czas pozwoli) rozszerzenie o orientację/kąt nachylenia
      korpusu — zakres: NIE pełne 6-DoF (brak kwaternionów, momentu
      bezwładności, momentów obrotowych — jak wyraźnie wykluczono w
      `thesis/plan_original.md`), tylko ograniczona PRĘDKOŚĆ KĄTOWA
      wychylenia wektora ciągu (realistyczny model siłownika TVC/gimbal:
      kąt nie może się zmienić natychmiast, tylko z ograniczoną
      prędkością).

      **Część 1 (warstwa fizyki + PID) ✅ ZWERYFIKOWANA W GŁÓWNYM KODZIE
      PROJEKTU** (`check_step50.py`). Zmiana łamiąca (jak krok 47) —
      wektor stanu rośnie z 7 do 9 liczb (`[x,y,z,vx,vy,vz,m,alpha,beta]`
      — kąt wychylenia staje się CZĘŚCIĄ STANU, nie czymś ustawianym od
      nowa co krok), wektor sterowania zachowuje 3 liczby, ale teraz to
      `[thrust, alpha_rate, beta_rate]` — PRĘDKOŚCI kątowe (rad/s), nie
      same kąty. Nowy parametr `max_tilt_rate=0,5 rad/s` (`params.py`).
      `clamp_control()` ogranicza teraz prędkość (było: kąt); nowa
      `clamp_state_angles()` ogranicza sam kąt do ±`max_tilt_angle`
      (fizyczny ogranicznik mechaniczny siłownika) — to jest limit na
      STAN, nie na sterowanie, stąd osobna funkcja. PID przebudowany na
      KASKADĘ: zewnętrzna pętla (błąd pozycji → żądany kąt, jak dawniej)
      + nowa wewnętrzna pętla (błąd kąta → komenda prędkości, proste
      wzmocnienie proporcjonalne `tilt_rate_gain=5,0`).

      Po drodze DWA błędy transkrypcji, ten sam wzorzec (pomylona nazwa
      zmiennej `max_tilt_angle` ↔ `max_tilt_rate`): (1) w `params.py`
      nowa linia omyłkowo PRZYPISAŁA do `max_tilt_angle` (nadpisując
      0,349 rad na 0,5), zamiast stworzyć nowe `max_tilt_rate`; (2) w
      `actuators.py`, `clamp_control()` ograniczało `alpha_rate`/
      `beta_rate` do `±max_tilt_angle` zamiast `±max_tilt_rate` — przez
      przypadkową zgodność liczbową (both ograniczenia dawały podobny
      rząd wielkości) pierwszy test wyglądał na poprawny, dopóki nie
      sprawdzono tempa narastania kąta, nie tylko wartości końcowej.

      **Wynik testów (`check_step50.py`):** zawis z zerową prędkością
      kątową — `alpha=beta=0,0` dokładnie, brak dryfu (Test 1); rampa z
      maksymalną prędkością — `alpha` po 0,3s = 0,15 rad (dokładnie
      `max_tilt_rate·0,3s`), nasyca się na `max_tilt_angle=0,349066 rad`
      ok. 0,7s później i tam zostaje (Test 2) — mechaniczny ogranicznik
      działa poprawnie. Pełne nominalne lądowanie PID z nowym,
      ograniczonym prędkościowo siłownikiem: błąd pozycji 31,81 m
      (baseline przed krokiem 50: 30,58 m), prędkość przyziemienia
      10,94 m/s (baseline: 10,83 m/s), paliwo 1772,46 kg (baseline:
      1772,47 kg) — Test 3. Niewielkie, fizycznie sensowne pogorszenie
      (opóźnienie siłownika w korekcie bocznej), nie błąd.

      **Część 2 (model MPC w CasADi) ✅ ZWERYFIKOWANA W GŁÓWNYM KODZIE
      PROJEKTU** (`check_step50_part2.py`). `controllers/mpc.py` dostał
      tę samą zmianę stanu/sterowania: `casadi_dynamics()` czyta teraz
      `alpha`/`beta` ze STANU (nie ze sterowania) i zwraca 9 liczb
      (ogon `[alpha_rate, beta_rate]` zamiast dawnego `[mass_rate]` na
      końcu — `mass_rate` zostaje w środku, nowe dwie pozycje są
      dodane); `build_mpc_nlp()`: `X = opti.variable(9, N+1)`;
      `add_state_and_actuator_constraints()`: granice sterowania
      (`U[1,:]`/`U[2,:]`) zmienione z `±max_tilt_angle` na
      `±max_tilt_rate`, oraz NOWE ograniczenie na sam stan
      (`X[7,:]`/`X[8,:]` do `±max_tilt_angle`) — odpowiednik
      `clamp_state_angles()`, ale jako właściwe ograniczenie NLP (stan w
      MPC jest zmienną decyzyjną na całym horyzoncie, nie czymś
      całkowanym krok po kroku, więc nie ma osobnego wywołania "clamp" —
      to ograniczenie JEST mechanicznym ogranicznikiem dla całego planu);
      blok sterowania zastępczego (fallback) w `simulate_mpc()`
      przebudowany na tę samą kaskadę co PID (żądany kąt → komenda
      prędkości, `tilt_rate_gain=5,0`); dodano też brakujące wywołanie
      `clamp_state_angles()` po każdym realnym kroku `rk4_step()` w
      `simulate_mpc()` (ten sam mechaniczny ogranicznik co w PID z
      Części 1, którego Część 1 nie mogła jeszcze dodać do pętli MPC).

      Po drodze TRZECI błąd transkrypcji, ten sam wzorzec
      (`max_tilt_angle` ↔ `max_tilt_rate`): w `add_state_and_actuator_
      constraints()` granice `alpha_rate`/`beta_rate` omyłkowo użyły
      `±max_tilt_angle` zamiast `±max_tilt_rate` — wykryte przez test,
      który próbował zmaksymalizować `alpha_rate` i dostał dokładnie
      `0,349066` (to jest `max_tilt_angle`) zamiast oczekiwanego `0,5`
      (`max_tilt_rate`); potwierdzone niezależnie przez pełny test
      zamknięto-pętlowy, gdzie zastosowana `alpha_rate` była zamrożona
      na `-0,34907` przy każdym z 5 kroków.

      **Wynik testów (`check_step50_part2.py`):** `casadi_dynamics()`
      zgadza się z prawdziwą `dynamics()` dokładnie (różnica = 0,0) —
      Test 1; granica prędkości `alpha_rate` poprawnie piętrzy się na
      `max_tilt_rate=0,5` — Test 2; NOWA granica na sam kąt poprawnie
      piętrzy się na `max_tilt_angle≈0,349066` NAWET gdy horyzont (50
      kroków × 0,1s przy prędkości 0,5 rad/s = do 2,5 rad bez tego
      ograniczenia) pozwoliłby pójść znacznie dalej — Test 3, dowód że
      to faktycznie ograniczenie na stan działa, nie przypadek; pełne
      zamknięto-pętlowe uruchomienie `simulate_mpc()` na 5 kroków: kąt
      realnie się zmienia (nie zamrożony na 0), zostaje w granicach,
      zero błędów solvera — Test 4.

      **Krok 50 w całości ZROBIONY.** Oba stretch goals (49 — opór
      aerodynamiczny, 50 — ograniczona prędkość kątowa siłownika) są
      teraz zweryfikowane w głównym kodzie. Stare skrypty eksperymentów
      (`experiment_b/c/e/f.py`, legacy `check_step3x/4x.py`) NIE zostały
      zretrofitowane do nowego 9-elementowego stanu — ten sam precedens
      co krok 47: są poprawnymi, historycznymi baseline'ami "przed
      zmianą", nie bugiem.

*Punkt kontrolny Fazy E: pełna, powtarzalna matryca eksperymentów w
`experiments/`.*

### Dodatkowa iteracja (2026-12-01, poza numeracją kroków) — tytuł pracy i trzeci algorytm

Przed przejściem do Fazy F zrealizowano dodatkową, nienumerowaną iterację,
wywołaną prośbą o znacznie lepsze wyniki PID/MPC do celów obrony pracy:

- **Odkrycie metodologiczne:** klasyczny regulator PID o stałych
  wzmocnieniach, oceniany tylko na `nominal_scenario()`, mylnie wygląda
  sprawnie — na pełnej 16-punktowej siatce (Eksperyment B) i w 20-próbowym
  teście Monte Carlo (Eksperyment E, ziarno 48) wynik to **0/16 i 0/20**,
  niezależnie od doboru wzmocnień.
- **Nowy, trzeci algorytm — naprowadzanie analityczne** (zamknięta forma,
  rodzina ZEM/ZEV + "suicide burn", zero członów PID,
  `simulate_guidance()`/`run_guidance()`): **16/16 i 20/20** na tych samych
  testach, pod zwiększonym `max_thrust=650000 N`. Klasyczny PID zachowany
  BEZ ZMIAN jako historyczny punkt odniesienia (`simulate_pid()`/
  `run_pid()`, oryginalne wzmocnienia) — trzy algorytmy, nie zastąpienie.
- **Częściowa naprawa regresji MPC po kroku 50** (`Qv=1,0→7,0` +
  `max_thrust=650000`): naprawia prędkość przyziemienia na scenariuszu
  nominalnym (0,915 m/s), ale **NIE generalizuje** — najgorszy punkt
  siatki (`r0=200, vz0=-80`) wciąż zawodzi (9,70 m / 4,61 m/s). MPC
  pozostaje strukturalnie niezmienione jako "prawdziwy" MPC (tylko
  kalibracja wag/parametrów, nie zmiana algorytmu).
- **Zmiana tytułu pracy** (uzgodniona z promotorem/studentem) na:
  *"Tworzenie oprogramowania w języku Python do symulacji, sterowania i
  statystycznej oceny odporności algorytmów lądowania rakiety (PID,
  naprowadzanie analityczne, MPC)"* — odzwierciedla trzy algorytmy i
  statystyczną (siatka + Monte Carlo) metodykę oceny odporności jako
  centralny temat pracy, nie tylko dodatek. Rozdziały 1, 2, 5, 6, 8-9 oraz
  strona tytułowa zaktualizowane pod nowy tytuł i trójstronne porównanie.
- Odczytano i uwzględniono oficjalną procedurę dyplomowania WZMiT UAFM
  (struktura pracy, formatowanie, wymagana długość 80-110 tys. znaków dla
  pracy inżynierskiej, 5 wymaganych załączników w tym deklaracja
  wykorzystania narzędzi SI).

Szczegóły techniczne i pełne wyniki: `thesis/docx/rozdzial_05_pid.md`
(p. 5.6), `thesis/docx/rozdzial_06_naprowadzanie.md` (p. 6.3),
`thesis/docx/rozdzial_07_mpc.md` (p. 7.12).

### Dodatkowa iteracja (2026-12-02, poza numeracją kroków) — odporność MPC

Druga dodatkowa, nienumerowana iteracja, skoncentrowana wyłącznie na MPC:
trzy próby naprawy odporności, bezpośrednio w prawdziwym kodzie (ten sam
precedens co iteracja z 2026-12-01), każda zwalidowana na pełnej 16-punktowej
siatce (Eksperyment B, teraz zrównoleglonej przez `ProcessPoolExecutor` —
wcześniej sekwencyjna) i pełnym 20-próbowym Monte Carlo (Eksperyment E,
ziarno 48), nie tylko na scenariuszu nominalnym:

- **Qzem (koszt boczny ZEM/ZEV w `stage_cost()`) — WYCOFANY.** Przetestowane
  wartości 0,05-5,0 albo nic nie zmieniają, albo **szkodzą** (im większe
  Qzem, tym gorsza prędkość przyziemienia na trudnych punktach siatki) —
  dominującym problemem na tych punktach jest prędkość WERTYKALNA, nie
  boczne niedolecenie, więc dodatkowy koszt boczny tylko odciąga siłę ciągu
  od hamowania. Pozostawiono `Qzem=0,0` (bez zmian).
- **Margines Isp w modelu planowania MPC — ZACHOWANY, realnie pomaga.**
  Nowa `derated_planning_params()` (`controllers/mpc.py`) planuje z Isp
  pomnożonym przez 0,85 (silnik "na papierze" gorszy niż w rzeczywistości),
  podczas gdy prawdziwa rakieta leci na prawdziwych parametrach — wyłącznie
  dla `experiment_e.py` (tam, gdzie faktycznie występuje niedopasowanie
  silnika). Naprawia DOKŁADNIE mechanizm "wygaśnięcia paliwa" z Eksperymentu
  E (próby z `isp_frac<1,0`, które wcześniej zawisały nad lądowiskiem do
  wyczerpania zbiornika) bez pogorszenia scenariusza nominalnego.
- **Fallback po niewykonalności solvera — ZASTĄPIONY prawem naprowadzania.**
  Stary, prowizoryczny fallback (tylko "zgaś vz, trzymaj pozycję") zamieniony
  na jeden krok już zwalidowanego prawa `simulate_guidance()` (suicide burn +
  ZEM/ZEV) — realna próba lądowania, nie tylko "poczekaj". Sam nie naprawia
  utraty paliwa na dłuższą metę, ale realnie uratował jeden punkt siatki
  (r0=10, vz0=-80) z jednym przejściowym niepowodzeniem solvera.
- **Wynik po wszystkich trzech zmianach:** Monte Carlo **3/20 → 7/20
  (15%→35%)**, siatka **5/16 (31%)** — pierwszy pełny przebieg siatki dla
  bieżących parametrów (Qv=7,0, max_thrust=650000), bez wcześniejszego
  punktu odniesienia do porównania.
- **Nowo odkryty, NIENAPRAWIONY czwarty mechanizm awarii — "pułapka wisu"
  przy wolnym opadaniu:** wszystkie 4 punkty siatki z vz0=-30 (najwolniejsze
  opadanie w zakresie testów) zawodzą przez wygaśnięcie paliwa (8-9
  niepowodzeń solvera), niezależnie od r0 i BEZ żadnego niedopasowania
  silnika — potwierdzone izolowanym testem A/B (ta sama geometria, inna
  tylko prędkość). Ani margines Isp, ani nowy fallback tego nie naprawiają;
  pozostaje jako osobny, otwarty problem na przyszłość.
- Pozostały, niezmieniony mechanizm: ograniczenie siły ciągu/czasu przy
  dużym r0 i/lub dużej prędkości opadania (np. r0=200,vz0=-80: identyczne
  liczby jak przed tą iteracją) — celowo nienaruszony, bo dalsze
  "uszczuplanie" planowanego ciągu groziło pogorszeniem właśnie tego punktu.

Szczegóły i pełne liczby: pamięć `project_mpc_robustness_investigation`.

### Dodatkowa iteracja (2026-12-03, poza numeracją kroków) — naprawa "pułapki wisu" bez rollbacku

Trzecia dodatkowa iteracja, bezpośrednio kontynuująca poprzednią: naprawa
nowo odkrytej "pułapki wisu" (vz0=-30) z poprzedniej iteracji, metodą
celowanego eksperymentu zamiast powrotu (rollback) do starej konfiguracji
ze step 46 (7/16, ale bez żadnej z późniejszych walidowanych poprawek:
ograniczenia prędkości obrotu silnika, marginesu Isp, lepszego fallbacku).

- **Diagnoza przez eliminację:** pełne porównanie parametrów step 46 → HEAD
  wykazało, że `Qv` (waga kosztu błędu prędkości) 1,0→7,0 jest jedynym
  zmienionym parametrem, który (a) ma realny wpływ na test siatki bez
  niedopasowania silnika, i (b) zaostrza (nie rozluźnia) koszt - w
  przeciwieństwie do `dry_mass`/`max_thrust`, które zostały rozluźnione.
- **Eksperyment: przeszukanie Qv** (`experiments/experiment_qv_sweep.py`,
  nowy skrypt) na 4 punktach vz0=-30 + scenariuszu nominalnym (strażnik
  regresji - to właśnie on wymusił Qv=7,0). Wartości {1; 3; 4; 4,5; 5; 5,5;
  6; 7}. Wynik nie jest monotoniczny (Qv=4,5 i 5,5 zawodzą na r0=10, ale
  Qv=4,0 i 5,0 - sąsiednie wartości - nie), co wskazuje na niestabilność
  solvera blisko granicy, nie gładką zależność.
- **Wybrane Qv\*=4,0** (zamiast dawnego 7,0): naprawia 3 z 4 punktów
  vz0=-30 z ZEREM niepowodzeń solvera na całym przeszukaniu, przy
  zachowaniu scenariusza nominalnego (prędkość przyziemienia 0,994 m/s,
  tuż pod granicą 1,0 m/s). Punkt r0=200,vz0=-30 pozostaje nienaprawiony
  przy każdym testowanym Qv (1-7) - to najdalszy/najwolniejszy "narożnik",
  ta sama kategoria co już znany, celowo nienaprawiony punkt
  r0=200,vz0=-80.
- **Pełna walidacja (siatka + Monte Carlo), nie tylko podzbiór:**
  - Siatka (Eksperyment B): **5/16 → 7/16** (wyrównuje historyczny wynik ze
    step 46, przy zachowaniu wszystkich późniejszych poprawek). Zyskano 3
    punkty (r0=10/75/150, vz0=-30), ale utracono jeden: r0=75,vz0=-60
    (prędkość przyziemienia 0,943→1,025 m/s - nowy, drobny "ledwo nie
    zdążył" o tym samym charakterze jak reszta pułapki wisu, przesunięty
    na inną prędkość opadania zamiast usunięty).
  - Monte Carlo (Eksperyment E): **7/20 → 8/20 (35%→40%)** - ŚCISŁA
    poprawa, żadna z 7 wcześniej zdanych prób nie została utracona, zyskano
    1 nową (próba 15, r0≈97, vz0≈-31 - dokładnie ten sam "wolne opadanie"
    przypadek).
- **Wniosek:** zaakceptowano Qv=4,0 jako nową wartość domyślną w
  `MpcWeights` - siatka wyrównuje najlepszy dotychczasowy wynik, Monte
  Carlo bije dotychczasowy rekord bez żadnej regresji, jeden drobny nowy
  "ledwo nie zdążył" na siatce uznano za akceptowalny koszt netto-pozytywnej
  zmiany (nie maskowany, udokumentowany jawnie).

Szczegóły i pełne liczby: pamięć `project_mpc_robustness_investigation`.

## Faza F — Pisanie pracy i finisz

- [x] 51. Weryfikacja numeryczna (czułość na krok czasowy, audyt naruszeń
      ograniczeń) — **zweryfikowane w głównym kodzie**
      (`src/rocket_landing/verification.py`,
      `experiments/experiment_verification.py`, `check_step51.py`).
      **Metoda:** ciąg i prędkość obrotu silnika są rekonstruowane
      DOKŁADNIE (bez błędu przybliżenia) z samej historii stanu —
      sterowanie jest utrzymywane stałe w obrębie jednego kroku RK4, a
      równania na masę/kąty nie zależą od stanu, który napędzają, więc
      RK4 integruje je dokładnie; potwierdzone przez porównanie z
      prawdziwym, zalogowanym sterowaniem MPC (błąd rekonstrukcji
      ~1e-7, czyli szum zmiennoprzecinkowy) — dzięki temu ten sam audyt
      działa jednolicie dla PID, naprowadzania i MPC, mimo że tylko
      `simulate_mpc()` zwraca własną historię sterowania.
      **Audyt naruszeń ograniczeń** (3 scenariusze: nominalny,
      $r_0=10$/$v_{z0}=-30$ — niedawno naprawiona "pułapka wisu", oraz
      $r_0=200$/$v_{z0}=-80$ — najtrudniejszy znany narożnik; wszystkie
      3 regulatory): **ZERO naruszeń** ciągu, prędkości obrotu, podłogi
      masy, kąta wychylenia i wysokości we WSZYSTKICH 9 przebiegach —
      niezależne potwierdzenie, że `clamp_control()`/
      `clamp_state_angles()` działają poprawnie od końca do końca.
      **Czułość na krok czasowy** (scenariusz nominalny, 3 wartości
      $dt$ na regulator): naprowadzanie praktycznie niezależne od $dt$
      (prędkość przyziemienia 0,22-0,22 m/s dla $dt\in\{0,025;
      0,05;0,1\}$); PID dryfuje umiarkowanie (10,56-11,02 m/s); **MPC
      jest realnie czułe na $dt$** — ponieważ $dt$ ustala też
      dyskretyzację własnego horyzontu NLP (nie tylko krok integracji
      rzeczywistej trajektorii), zagęszczenie z produkcyjnego 0,1 s do
      0,05 s (ten sam ~24 s horyzont, $N$ przeskalowane) przesuwa
      prędkość przyziemienia z 0,99 do **1,06 m/s — na scenariuszu
      nominalnym, tuż ZA granicą miękkiego lądowania**, podczas gdy
      rozrzedzenie do 0,2 s poprawia ją do 0,92 m/s. Dzisiejsze wyniki
      MPC są związane z wybraną dyskretyzacją $dt=0,1$ s, nie są
      rozwiązaniem zbieżnym względem $dt$ — odnotowane jako otwarte
      ograniczenie do rozdziału 10.4/11.3, NIE naprawione tutaj (to
      pytanie o ponowne dostrojenie, poza zakresem samej weryfikacji w
      kroku 51).
- [x] 52. Rozdział: metodologia i model matematyczny — **treść już
      napisana wcześniej** (`thesis/docx/rozdzial_03_model.md` §3.1-3.5,
      `rozdzial_08_metodyka.md` §8.1-8.4, przy pisaniu rozdziałów 3/4 i
      8 w trakcie Faz C/E); ten krok to końcowy AUDYT zgodności z
      aktualnym kodem, nie pisanie od nowa. Znaleziono i naprawiono
      realną niezgodność: §3.3 (tabela wartości liczbowych modelu)
      cytowała `m_dry = 22000 kg`, `T_max = 400000 N`,
      `rate_max = 0{,}5 rad/s` — wartości sprzed kroków 46/48/50.
      Aktualny `params.py` ma `dry_mass=20000`, `max_thrust=650000`,
      `max_tilt_rate=1.0` (potwierdzone odczytem pliku). Poprawiono
      §3.3 na aktualne wartości wraz z uzasadnieniem każdej zmiany
      (rezerwa paliwa krok 48, ciąg vs. najtrudniejszy narożnik Monte
      Carlo krok 46, sztywność NLP blisko przyziemienia krok 50).
      Rozdział 8 (metodyka) sprawdzony — bez niezgodności, kryterium
      7/16 w §8.1 nadal aktualne po naprawie "pułapki wisu" (p. krok
      dodatkowy 2026-12-03).
- [x] 53. Rozdział: sformułowanie i implementacja MPC — **treść już
      napisana wcześniej** (`rozdzial_07_mpc.md` §7.1-7.14, Fazy D/E);
      ten krok to audyt zgodności z `controllers/mpc.py`, nie pisanie od
      nowa (ten sam wzorzec co krok 52). Znaleziono i naprawiono TRZY
      realne niezgodności:
      1. §7.5-7.6 opisywały stan 7-elementowy i kąty `alpha`/`beta` jako
         STEROWANIA (macierz `7×(N+1)`) — poprawne dla Fazy D (kroki
         30-39), ale nieaktualne od kroku 50 (stan 9-elementowy,
         `9×(N+1)`, kąty jako stan, sterowanie przez `alpha_rate`/
         `beta_rate`). Dodano notę w statusie rozdziału wskazującą
         wprost, które podrozdziały opisują formę PRZED krokiem 50 (ta
         sama konwencja co nota w rozdziale 3.1) — nie przepisano samych
         §7.5-7.6, żeby nie zatrzeć historii rozwoju.
      2. Wzór funkcji celu w §7.4 cytował nieistniejącą wagę `Pf`
         (odrębną dla prędkości terminalnej) — kod (`terminal_cost()`)
         używa JEDNEJ wagi `Qf` dla pozycji i prędkości razem. Wzorowi
         brakowało też członu `Qzem` (koszt ZEM/ZEV, dodany w sesji
         2026-12-02, domyślnie 0). Poprawiono wzór i opis wag.
      3. **Najważniejsze znalezisko:** §7.11 opisywało ograniczenie
         końcowe `||r_N-r_pad||²<=eps_r²`/`||v_N||²<=eps_v²` jako w 100%
         twarde (`opti.subject_to(...)`, "nie jako składnik kosztu") —
         kod pokazuje, że jest ono w rzeczywistości ZŁAGODZONE zmienną
         swobody (`slack_r`/`slack_v >= 0`, dodane do ograniczenia jako
         `<= eps² + slack`, z dużą karą `slack_penalty=100000` w
         koszcie) — solver sięga po `slack>0` właśnie wtedy, gdy ścisły
         próg jest naprawdę niewykonalny, zamiast zgłosić `INFEASIBLE`
         bez żadnego rozwiązania. To wyjaśnia częściowo wzór "twardego
         niedolotu" z §7.14 (prędkość przyziemienia 1,01-1,46 m/s, tuż
         ZA progiem) — dodano precyzujący akapit w §7.11.
- [x] 54. Rozdział: eksperymenty i wyniki (tabele/wykresy z Fazy E) —
      pełny audyt + odświeżenie rozdziału 9
      (`rozdzial_09_10_11_dodatki_szkielet.md`) w sesji 2026-12-03,
      ten sam wzorzec audytu co kroki 52/53 (treść już napisana
      wcześniej w Fazach D/E, krok 54 to weryfikacja + aktualizacja
      pod obecną konfigurację `max_thrust=650000`, `Qv=4,0`, margines
      Isp 0,85, nie pisanie od nowa).

      Znaleziska i naprawy:
      1. **Artefakt wyczerpania paliwa w Monte Carlo (§9.5) zniknął
         całkowicie.** Pierwotny przebieg (sprzed poprawek z rozdziałów
         7.12-7.14) miał `fails≈9-10/20` (pętla "wisu" przy
         `isp_frac<1,0`); świeży przebieg z aktualnym kodem ma
         `fails=0/20` we WSZYSTKICH próbach. Korelacja
         `isp_frac<1,0 → porażka` osłabła z deterministycznej
         (12/12 w starym przebiegu) do 8/13 — rzeczywistym czynnikiem
         jest teraz róg "duże r0 + duże |vz0|", zgodny z wzorem z
         siatki (§9.2), nie niezgodność silnika per se.
      2. **Błąd kolejności paneli** w `experiment_b.py::
         plot_success_failure_map()` i `experiment_e.py::
         plot_mc_scatter()` — kolejność PID-Naprowadzanie-MPC nie
         zgadzała się z narracją "od najsłabszego do najlepszego"
         (PID→MPC→Naprowadzanie) użytą we wszystkich tabelach tekstu.
         Naprawiono, oba wykresy (`expreriment_b_map.png`,
         `experiment_e_scatter.png`) odświeżone pełnym przebiegiem od
         zera (siatka: 3593 s ≈ 60 min, 16 punktów; Monte Carlo:
         5720 s ≈ 95 min, 20 prób) i zweryfikowane wizualnie —
         wyniki liczbowe identyczne z poprzednim przebiegiem
         (PID 0/16 i 0/20, Naprowadzanie 16/16 i 20/20, MPC 7/16 i
         8/20), zmieniła się tylko kolejność paneli.
      3. Dodano trzy nowe wykresy "showy" (inspirowane referencyjnymi
         wizualizacjami 3D) w nowym module
         `experiments/experiment_f_trajectories.py`:
         `experiment_f_three_way_3d.png` (PID/MPC/Naprowadzanie, 3
         panele 3D, scenariusz nominalny), `experiment_f_three_way_
         height.png` (wysokość vs. czas, nałożone), oraz
         `experiment_f_guidance_fan.png` ("wachlarz" 6 trajektorii
         Naprowadzania z różnych punktów siatki §9.2, kolor sekwencyjny
         `viridis` kodujący `r0`). Stały konwent kolorów na całą pracę:
         PID `#257de0`, MPC `#f47230`, Naprowadzanie `#00b894`
         (skala kategoryczna, nie cyklowana).
      4. §9.1 (scenariusz nominalny), §9.3 (wiatr/błąd IC/niezgodność
         modelu) i §9.5 (Monte Carlo) uzupełnione świeżymi tabelami
         trójstronnymi (sesja 2026-12-03) i wnioskami — kluczowe:
         **MPC przechodzi próg §8.1 na scenariuszu nominalnym "o
         włos"** (0,994 m/s, margines 0,006 m/s), ale **zawala próg
         pod KAŻDYM z trzech testowanych zakłóceń** (wiatr: 0,99→
         1,22 m/s; błąd IC: 0,99→1,34 m/s; niezgodność modelu:
         1,01 m/s), podczas gdy **Naprowadzanie zostaje odporne w
         każdym przypadku** (przyziemienie ≤0,27 m/s), kosztem
         wyższego zużycia paliwa (3093 kg vs. 1772 kg PID / 1928 kg
         MPC) — główny argument liczbowy rozdziału 10 na rzecz
         regulatora naprowadzania jako najbardziej odpornego z trzech
         podejść.
- [x] 55. Rozdział: wnioski i ograniczenia + finalny `README.md` z instrukcją
      odtworzenia — sesja 2026-12-03. Dopisano brakujące podrozdziały
      rozdziału 10/11 (`rozdzial_09_10_11_dodatki_szkielet.md`), wszystkie
      jako synteza już wcześniej zweryfikowanych wyników (bez nowych
      przebiegów): §10.1 (porównanie trzech regulatorów na scenariuszu
      nominalnym), §10.2 (synteza odporności z siatki/zakłóceń/Monte
      Carlo — kluczowe zdanie: sukces MPC na scenariuszu nominalnym nie
      przenosi się na żadne z trzech pojedynczych zakłóceń z §9.3),
      §10.4 (sześć punktów ograniczeń: model fizyczny, niezbieżność
      $dt$ dla MPC, złagodzenie ograniczenia końcowego solverem,
      rozmiar próby Monte Carlo, koszt obliczeniowy MPC — mediana
      2301 s/próbę, parametry edukacyjne pojazdu), rozdział 11 w
      całości (11.1 odpowiedź na pytanie badawcze z rozdziału 1.2:
      Naprowadzanie > MPC > PID pod względem odporności, z udokumentowanym
      kosztem każdego podejścia; 11.2 sześciopunktowy wkład pracy;
      11.3 sześć konkretnych rozszerzeń). `README.md`'s sekcja
      "Running it" rozbudowana z jednej komendy pytest do pełnej
      tabeli poleceń odtwarzających każdy eksperyment z rozdziału 9
      (`python -c "from experiments.X import Y; Y()"` dla każdego,
      z orientacyjnym czasem wykonania — grid ~60 min, Monte Carlo
      ~95 min, resztę sekundy/minuty) plus nota o
      `ProcessPoolExecutor`/`max_workers` dla maszyn z mniej niż ~10
      rdzeniami.
- [ ] 56. Polerowanie pracy dyplomowej po pierwszym czytaniu całości —
      sesja 2026-12-04. **Zrobione:** (1) naprawiono rozstrzelone litery
      w blokach kodu w `.docx` — przyczyna: styl "Source Code" w
      `reference.docx` dziedziczył `jc="both"` (justowanie) przy
      wyłączonym zawijaniu wierszy, co rozciągało odstępami między
      literami każdą linię blokowaną poza ostatnią; naprawione przez
      dodanie `<w:jc w:val="left"/>` we właściwym miejscu schematu OOXML
      `w:pPr` (pierwsza próba w złym miejscu była po cichu ignorowana
      przez pandoc przy przebudowie — pandoc re-serializuje dzieci
      `pPr` we własnej kanonicznej kolejności). (2) potwierdzono (strona
      11 §1.1 procedury uczelnianej), że tytuł pracy musi być w całości
      wielkimi literami, bez cudzysłowu i bez kończącego punktu — bieżący
      tytuł już to spełnia. (3) naprawiono numerację bibliografii, która
      pokazywała "1." przy każdej pozycji (przyczyna: przeplot
      numerowanej listy markdown z sąsiednimi akapitami powodował, że
      pandoc/Word traktował każdą pozycję jako osobną listę, zaczynającą
      numerację od nowa; naprawione przez usunięcie składni listy
      markdown na rzecz literalnych pogrubionych znaczników `**[1]**`…
      `**[9]**`). (4) poprawiono zgodność bibliografii z procedurą
      uczelnianą (strona 12 §1.6: cytować tylko pozycje faktycznie
      przywołane w tekście) — 4 z 10 pozycji nie były cytowane w żadnym
      rozdziale, usunięte. (5) przegląd i poprawki wielkich liter użytych
      do nieformalnego podkreślenia w środku zdań w całej pracy (zamiast
      pogrubienia/kursywy). (6) regulator naprowadzania analitycznego
      (Guidance) dostał własne miejsce, równe PID i MPC: rozdział 5
      (dawniej "Regulator bazowy PID oraz naprowadzanie analityczne",
      z Guidance jako podrozdział 5.7) rozbity na dwa osobne rozdziały —
      5 = PID (bez zmian poza usunięciem §5.7), 6 = Naprowadzanie
      analityczne (nowy plik `rozdzial_06_naprowadzanie.md`, §6.1-6.3) —
      z przenumerowaniem 6(MPC)→7, 7(Metodyka)→8, 8/9/10→9/10/11 i
      pełnym przeglądem/poprawką odwołań "rozdział N" w całej pracy
      ORAZ w `README.md`/`docs/assumptions.md` (filename/§-referencje);
      `README.md`'s architektura też poprawiona (`simulation.py`'s bullet
      teraz explicte wymienia `simulate_guidance()`, zamiast chować go w
      nawiasie przy `controllers/`). (7) przegląd pracy pod kątem
      narracji w stylu "dziennika iteracji" i przepisanie na dopracowany
      wynik końcowy — usunięto powtórzone "przed/po kalibracji" akapity
      w rozdziale 9 (eksperymenty A/B/C), skrócono historię dwuetapowej
      poprawki Monte Carlo (margines Isp + Qv=4.0) do jednego zdania z
      finalnym wynikiem 8/20; rozdziały 7 (MPC) i 8 (metodyka) okazały
      się już czyste (bez chronologii sesji) po wcześniejszym cięciu pod
      limit długości. Wszystkie liczbowe wyniki i najważniejsze
      metodologicznie odkrycia (przeuczenie PID, badanie odporności MPC)
      zachowane. Finalny `praca_dyplomowa.docx` po wszystkich zmianach:
      **98 404 znaków** (wymagany zakres uczelniany dla pracy
      inżynierskiej, procedura str. 15 §2.6: **80 000-110 000**;
      poprzednio błędnie zapisany tu jako 95 000-100 000, poprawione
      2026-12-04 po ponownym sprawdzeniu PDF-u źródłowego).
      **Zlecone do
      ręcznego przepisania** (zgodnie z konwencją `CODE_TO_BE_REWRITTEN.py`):
      rozszerzenie pokrycia testami jednostkowymi modułów bez testów
      (`actuators.py`, `controllers/environment.py`, `controllers/mpc.py`,
      `controllers/pid.py`, `metrics.py`, `reference.py`, `simulation.py`,
      `verification.py`, plus brakujące przypadki w `dynamics.py`/
      `params.py`) oraz cztery nowe wykresy podsumowujące (słupkowy
      success-rate, rozrzut paliwo-vs-odporność, porównanie zakłóceń,
      czas rozwiązywania NLP MPC per krok) w nowym
      `experiments/experiment_g_summary_plots.py`. **Incydent procesowy:**
      w trakcie tego kroku dwa subagenty w tle omyłkowo zapisały kod
      bezpośrednio do repo (9 plików `tests/test_*.py`,
      `experiments/experiment_summary_plots.py`, 3 pliki `.png`) — z
      naruszeniem tej samej zasady scratchpada, którą już raz naprawiano
      wcześniej w tym projekcie; wykryte i naprawione: subagenty
      zatrzymane, pliki usunięte, specyfikacja pozostaje wyłącznie w
      `CODE_TO_BE_REWRITTEN.py` do ręcznego przepisania.
- [ ] 57. Przygotowanie do części ustnej egzaminu dyplomowego dotyczącej
      pracy (trzecie pytanie egzaminacyjne) — **korekta zakresu
      (sesja 2026-12-03)**: egzamin dyplomowy jest w 100% USTNY
      (`procedura_dyplomowania_na_kierunkach_studiow_prowadzonych_na_
      wzmit.pdf`, część II §3) — 3 pytania: dwa losowane z ogólnej
      listy zagadnień z całego toku studiów, trzecie dotyczy pracy
      dyplomowej; w całym dokumencie NIE występuje żaden wymóg
      prezentacji, slajdów ani nagrania demo (jedyne wystąpienie słowa
      "prezentacja" dotyczy wykresów/tabel WEWNĄTRZ samej pracy, nie
      ustnej prezentacji). Pierwotny zakres tego kroku (slajdy, nagranie
      demo, raport po angielsku) był błędnym pomieszaniem wymogu
      formalnego z materiałem portfolio na CV/LinkedIn — **nie jest
      wymagany do obrony**, odłożony jako osobna, jawnie opcjonalna
      aktywność poza krokami 57/58. Nowy zakres kroku 57: przygotować
      się merytorycznie do odpowiedzi na trzecie (tematyczne) pytanie —
      streszczenie całej pracy ustnie, swobodne poruszanie się po
      liczbach z rozdziałów 9-11 bez notatek.
- [ ] 58. Próba obrony: pytania o niezbieżność MPC względem kroku
      czasowego (§10.3/10.4b), niewystarczający ciąg na dalekich/szybkich
      narożnikach siatki (§9.2/10.2), weryfikację modelu (§10.3), i
      kompromis dokładność/odporność/czas obliczeń między trzema
      regulatorami (§10.1/10.2/11.1) — ustne pytania i odpowiedzi, bez
      żadnych materiałów pomocniczych (slajdów) wymaganych do ich
      zadania czy oceny.
