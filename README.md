# A330 Neural-PID Intermediate Delivery

Промежуточный исследовательский snapshot системы управления Airbus A330 в X-Plane 12.

## Scope

В поставку входит управление на ILS-заходе и при посадке. Целевые отказы:

1. Некорректная или неполная конфигурация шасси.
2. Отказ стабилизатора на пикирование или кабрирование.
3. Нарушение тяги или отказ одного двигателя.

Пробег, руление, носовая стойка, реверс и отказ ILS не входят в текущую часть работы. ILS используется только как источник наведения.

Некоторые UDP packet fields и совместимый код rollout могут оставаться внутри монолитного XPPython bridge, чтобы не ломать протокол исходного проекта. Они не входят в поставочные сценарии, обучение или критерии готовности.

## Состав

- `xp_pid_bridge/` - классический PID, каскадный контроллер, пакеты UDP, observer и safety-контракты.
- `plugin/` - XPPython3 bridge и spawn-плагин для X-Plane 12.
- `config/pid_profiles/` - frozen baseline, bounded-K профили и настроенные fault-кандидаты.
- `scripts/` - запуск PID, сбор телеметрии, обучение и shadow-инференс Neural-PID.
- `models/` - промежуточные модели scheduler/observer и их метрики.
- `datasets/step3_pid_corrections_v0/` - компактный обучающий датасет PID-поправок.
- `examples/scenarios/` - примеры сценариев трёх целевых групп отказов.
- `tests/` - основные unit/regression tests поставочного snapshot.

## PID-профили

- Frozen strict baseline: `baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json`.
- Accepted legacy baseline: `config/pid_profiles/pid_v2_accepted.json`.
- Bounded adaptive candidates: `config/pid_profiles/g006_bounded_k_v1/configs/`.
- Fault-oriented candidates: `config/pid_profiles/tuned_examples/`.

Только frozen baseline считается опорным. Fault-oriented и bounded-K профили являются промежуточными кандидатами и требуют повторной live-валидации на совпадающем сценарии и seed.

## Установка Python

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

## Запуск frozen PID

Установить файлы из `plugin/` в `Resources/plugins/XPPython3`, выполнить `Reload Scripts`, затем запустить:

```powershell
python .\scripts\run_pid_controller.py --config .\baselines\xppython_udp_uuee06r_ils_strict_20260710\config\pid_ils_strict.json
```

## Shadow-инференс промежуточной модели

Модель только предлагает PID-поправки и не управляет самолётом:

```powershell
python .\scripts\neural_pid_shadow_advisory.py `
  --model .\models\neural_pid_tuner_v1_multihead\model.json `
  --scenario .\examples\scenarios\uuee06c_a330_fault_engine_asymmetry_25.json `
  --out-dir .\shadow_output
```

В summary должно оставаться `applied_to_controller=false`.

## Повторное обучение

```powershell
python .\scripts\train_neural_pid_multihead_tuner.py `
  --dataset .\datasets\step3_pid_corrections_v0\best_pid_corrections_dataset.jsonl `
  --out-dir .\models\retrained_multihead
```

## Проверка

```powershell
python -m unittest discover -s tests -p "test_*.py"
```

## Ограничения промежуточной версии

- Текущий scheduler использует weighted multi-head ridge, то есть это ML baseline архитектуры Neural-PID, а не финальная глубокая нейросеть.
- Observer также является offline ridge/residual prototype и не подключён к live controller.
- Legacy dataset содержит дополнительные disturbance-категории и старые ILS/sensor-сценарии. Финальную модель нужно переобучить на очищенном трёхотказном датасете.
- PPO запрещён до завершения supervised scheduler, shield, shadow и live A/B validation.
- Нейросетевой код не выдаёт прямые команды рулям, тяге или тормозам.

Подробности приведены в `MODEL_CARD.md` и `docs/`.
