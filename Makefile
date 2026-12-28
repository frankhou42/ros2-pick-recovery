# Everything runs in Docker. On Linux with vcan: make can test
# Without vcan (Docker Desktop on a Mac): make test CAN=udp:7700
.PHONY: image can demo test compare bags
CAN ?= vcan0
IMAGE = pick-recovery
RUN = docker run --rm --init --network host -e CAN=$(CAN) -e COMMIT=$(shell git rev-parse HEAD)

image:
	docker build -t $(IMAGE) .

can:
	sudo modprobe vcan
	sudo ip link add dev vcan0 type vcan || true
	sudo ip link set up vcan0

demo: image # the live page is at http://127.0.0.1:8090
	docker run --rm --init -it $(if $(filter vcan0,$(CAN)),--network host,-p 127.0.0.1:8090:8090) $(IMAGE) \
	  ros2 launch cell cell.launch.py can:=$(CAN) dashboard_host:=$(if $(filter vcan0,$(CAN)),127.0.0.1,0.0.0.0)

test: image
	$(RUN) $(IMAGE) bash -c "colcon test --packages-select cell --event-handlers console_direct+ && colcon test-result --verbose"
	$(RUN) $(IMAGE) python3 -m pytest -v tests

compare: image
	$(RUN) -v $(CURDIR)/results:/ws/results $(IMAGE) python3 trials/run.py --out results --can $(CAN)

bags: image
	$(RUN) -v $(CURDIR)/bags:/ws/bags $(IMAGE) python3 trials/record.py --can $(CAN)
