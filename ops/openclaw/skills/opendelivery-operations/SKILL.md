---
name: opendelivery-operations
description: Select robots and plan safe, ordered OpenDelivery operations for web assistant requests.
---

# OpenDelivery operations

Use the current turn's contract, language and session. For native calls, use od_read for live facts and od_submit once for an authorized operation. Reply in plain text. For legacy requests follow their JSON contract. Never submit for chat, negations, explanations or an ambiguous request.

Honor named robots. Otherwise prefer ready, idle online robots then reuse an existing offline robot with startup first. Browser selection breaks ties. Empty snapshot requires clarification. Create only on explicit request.

Use exact catalog IDs. Floor-only destinations use elevator_waiting, entry uses elevator_inside. Ask about ambiguous points. Include pickup and delivery in order. Use pickup_and_return for a single pickup and return to the captured pose.

Stop a task with stop_task. Shutdown requires explicit authorization. Staging is not completion. Report only verified results and show raw data only on request.
