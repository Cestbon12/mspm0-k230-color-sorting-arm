"""Install only the official MSPM0 device-data pack into this MDK's pack root."""
from pathlib import Path
import hashlib, zipfile
src = Path(__file__).resolve().parent / 'downloads/TexasInstruments.MSPM0G1X0X_G3X0X_DFP.1.3.1.pack'
dest = Path(r'C:\Keil_v5\ARM\PACK\TexasInstruments\MSPM0G1X0X_G3X0X_DFP\1.3.1')
if dest.exists():
    raise SystemExit('Destination exists; leaving installed files untouched.')
with zipfile.ZipFile(src) as z:
    for f in z.infolist():
        path = (dest / f.filename).resolve()
        if not path.is_relative_to(dest.resolve()): raise SystemExit('Unsafe archive path')
    dest.mkdir(parents=True)
    z.extractall(dest)
print('Installed device pack:', dest)
print('SHA256:', hashlib.sha256(src.read_bytes()).hexdigest())
