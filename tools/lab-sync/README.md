# Lab Sync for Windows

The existing private installation remains canonical. This portable copy preserves the parser, read-only collection and report format. It deliberately leaves Wi-Fi selection to Windows. It has no stored serial, adapter ID, profile or credentials. Do not replace an existing installation with this copy.

1. Copy this folder outside Git to a fresh private directory. Use Windows, Python 3 with the py launcher and Android Studio platform-tools under %LOCALAPPDATA%/Android/Sdk. Obtain the paired Hub serial privately from the team. Set FTC_HUB_SERIAL in the launching process environment. Missing or mismatched identity must block collection.
2. For separately authorized collection only, attach the paired USB connection or manually select the saved Hub Wi-Fi profile first. The PC may lose internet. Run **Start FTC Lab.cmd**. USB takes precedence. The client retries ADB at 192.168.43.1:5555 and checks the physical serial on both transports. It never configures the Hub. Return to normal Wi-Fi manually.
3. Quit with Q before precision tests. Stop monitoring completely to eliminate its traffic. After a locally confirmed stop, resume and use S only if the lifecycle signal is uncertain. P pauses between scans. Log messages cannot establish standstill or cooldown.
4. Check the last verified scan and Dashboard.html. Compare session, version and observation sidecars before analysis. /sdcard/FIRST/data is read using ADB. Content checks on the Hub and after copying detect changes. Local raw paths group revisions by hashed device, SHA-256 and filename. Keep older revisions. Protect FTC-Analysis.zip, logs, dashboard, status and raw files as private data. Avoid concurrent collectors.

Offline test only: run `py -3 -B test_wireless.py` here. It uses mocks, a fake serial and temporary files. This portable variant has no on-device acceptance test. Never use a test archive as a live data source.
