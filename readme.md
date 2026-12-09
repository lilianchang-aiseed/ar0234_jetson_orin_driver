
use below alias (write in ~/.bashrc)
```bash
switch_driver

camera_external_trigger 
```
choose the right driver (ar0234 quad) and reboot

use below command to test camera: 

launch trigger
```bash
python Projects/ar0234/tools/external_trigger/gpio_i2c_trigger.py --pin 7 --hz 5
```

With screen:
```bash
bash /home/nvidia/Projects/ar0234/tools/show-cam-test/nvargus-cam-test.sh 0
bash /home/nvidia/Projects/ar0234/tools/show-cam-test/v4l2-cam-test.sh 0
```

no screen: 
```bash
python3 /home/nvidia/Projects/ar0234/tools/show-cam-test/check_4cam_sync.py
```
check the timestamp when orin received the image from camera

launch ros2 node

