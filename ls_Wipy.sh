mpremote exec "
import os
for f in os.listdir('/flash'):
    print(f, os.stat('/flash/' + f)[6])
"

