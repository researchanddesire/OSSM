# OSSM emulator runs in a container: PlatformIO, Espressif QEMU, the Xtensa GDB and the tooling.
#
#   docker build -t ossm-emulator -f software/scripts/emulator/Dockerfile software/scripts/emulator
#   docker run --rm -v "$PWD:/repo" -v ossm-emu-home:/home/emu/.cache/ossm-emulator ossm-emulator \
#       run --ref staging --scenario stroke-engine --out /repo/emulator-runs
#   docker run --rm -p 127.0.0.1:8765:8765 -v "$PWD:/repo" -v ossm-emu-home:/home/emu/.cache/ossm-emulator \
#       ossm-emulator serve --ref staging --host 0.0.0.0
#
# The repository is mounted, not copied: the image holds no firmware source, build or credentials.
FROM python:3.12-slim-bookworm

RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl git xz-utils libslirp0 libsdl2-2.0-0 \
      libglib2.0-0 libpixman-1-0 libgcrypt20 \
 && rm -rf /var/lib/apt/lists/*

COPY requirements.txt setup.sh /opt/ossm-emulator-setup/
RUN pip install --no-cache-dir -r /opt/ossm-emulator-setup/requirements.txt \
 && bash /opt/ossm-emulator-setup/setup.sh /opt/ossm-emulator-tools

RUN useradd --create-home emu \
 && mkdir -p /home/emu/.cache/ossm-emulator \
 && chown -R emu:emu /home/emu/.cache \
 && git config --system --add safe.directory '*'
USER emu
ENV OSSM_EMU_TOOLS=/opt/ossm-emulator-tools \
    PYTHONUNBUFFERED=1
WORKDIR /repo
EXPOSE 8765
ENTRYPOINT ["python", "/repo/software/scripts/emulator/ossm_emu.py"]
CMD ["doctor"]
