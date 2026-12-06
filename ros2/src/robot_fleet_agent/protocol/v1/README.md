# Robot protokolü v1: test vektörleri

`orchados.robot/1` mesajlarının örnekleri ve maraba durum eşlemesi. Sözleşme: `docs/arayuzler.md`, "Robot görev protokolü".

- `vectors/valid/`: geçerli mesajlar; `vectors/invalid/`: reddedilmesi gerekenler.
- `state-map.json`: maraba durumu → protokol `mission_state`.
- İsteğe bağlı alanlar: `instant_action.pause_evening.json` ve `instant_action.resume_morning.json` (`reason`), `order_ack.rejected_charging.json` (`ready_at`), `action_result.undock_failed.json`.
- Kamera (geriye uyumlu ek): `state.camera.json`, `camera_request.front.json`, `camera_request.pano360.json`, `snapshot.requested.json`, `snapshot.self_paused.json`, `snapshot.pano360.json`, `camera_result.busy.json`, `video_signal.{offer,answer,ice,bye}.json` ve `robot_fetch_order` cevabı `fetch.camera_requests.json` (zarfsız); geçersizler `camera_request.unknown_kind.json`, `snapshot.bad_sha256.json`, `snapshot.requested_without_request.json`, `camera_result.ok_true.json`, `video_signal.unknown_type.json`, `video_signal.answer_without_sdp.json`.
- İstasyon ağı (geriye uyumlu ek, `docs/superpowers/specs/2026-12-05-istasyon-agi-design.md` §7): `transit` görevi `order.transit.json` (sonunda yanaşma), `order.transit_no_dock.json` (parsel girişinde biter), `order.transit_from_area.json` (`area` ile, parselin içinden rotanın başına); `order.dock` ve sitede `station` + `route` taşıyan iş siparişi `order.coverage_dock.json`; `state.dock` ve `state.transit` ile `state.docked_at.json`; `order_ack.transit_far.json`, `order_result.off_route.json`; geçersizler `order.transit_unknown_route.json` (sitede olmayan rota), `order.dock_unknown_station.json` (sitede olmayan istasyon). Rotalar en çok 5 m aralıkla sıklaştırılmıştır; koordinatlar sentetiktir.
- `SHA256SUMS`: bu klasördeki her dosyanın özeti.

Kaynak burasıdır. Kopyası `maraba/ros2/src/robot_fleet_agent/protocol/v1/` altındadır ve değiştirilmeden alınır; tek taraflı değiştirilmez.
