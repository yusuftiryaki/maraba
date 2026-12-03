# Robot protokolü v1: test vektörleri

`orchados.robot/1` mesajlarının örnekleri ve maraba durum eşlemesi. Sözleşme: `docs/arayuzler.md`, "Robot görev protokolü".

- `vectors/valid/`: geçerli mesajlar; `vectors/invalid/`: reddedilmesi gerekenler.
- `state-map.json`: maraba durumu → protokol `mission_state`.
- İsteğe bağlı alanlar: `instant_action.pause_evening.json` ve `instant_action.resume_morning.json` (`reason`), `order_ack.rejected_charging.json` (`ready_at`), `action_result.undock_failed.json`.
- `SHA256SUMS`: bu klasördeki her dosyanın özeti.

Kaynak burasıdır. Kopyası `maraba/ros2/src/robot_fleet_agent/protocol/v1/` altındadır ve değiştirilmeden alınır; tek taraflı değiştirilmez.
