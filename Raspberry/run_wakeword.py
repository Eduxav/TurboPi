#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import argparse
import pvporcupine
from pvrecorder import PvRecorder

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--access_key", required=True, help="AccessKey do Picovoice Console")
    ap.add_argument("--ppn", default="/home/pi/RaspBot_V1.1/models/picovoice/Raspe_pt_raspberry-pi_v4_0_0.ppn")
    ap.add_argument("--model", default="/home/pi/RaspBot_V1.1/models/picovoice/porcupine_params_pt.pv")
    ap.add_argument("--sensitivity", type=float, default=0.65)
    ap.add_argument("--device_index", type=int, default=-1, help="-1 = default")
    args = ap.parse_args()

    porcupine = pvporcupine.create(
        access_key=args.access_key,
        keyword_paths=[args.ppn],
        model_path=args.model,
        sensitivities=[args.sensitivity],
    )

    recorder = PvRecorder(device_index=args.device_index, frame_length=porcupine.frame_length)

    print("✅ Porcupine pronto")
    print(f"ppn:   {args.ppn}")
    print(f"model: {args.model}")
    print(f"sens:  {args.sensitivity}")
    print("🎧 Escutando... Ctrl+C para sair\n")

    try:
        recorder.start()
        last = 0.0
        hold_s = 1.0

        while True:
            pcm = recorder.read()  # lista de int16 do tamanho frame_length
            keyword_index = porcupine.process(pcm)

            if keyword_index >= 0:
                now = time.time()
                if now - last >= hold_s:
                    last = now
                    print(f"🚀 Wake word DETECTADA! idx={keyword_index}  ({time.strftime('%H:%M:%S')})")
                    # TODO: aqui você chama sua ação (acender led, iniciar STT, etc.)

    except KeyboardInterrupt:
        print("\n👋 Saindo...")
    finally:
        recorder.stop()
        recorder.delete()
        porcupine.delete()

if __name__ == "__main__":
    main()
