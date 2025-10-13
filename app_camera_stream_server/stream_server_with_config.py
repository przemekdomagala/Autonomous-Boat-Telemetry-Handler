import asyncio
import threading
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from fastapi import FastAPI, Request
from fastapi.responses import HTMLResponse
import uvicorn
from aiortc import RTCPeerConnection, RTCSessionDescription, VideoStreamTrack
from av import VideoFrame

# ---------------- ROS2 część ----------------
latest_frame = None
bridge = CvBridge()

class CameraSubscriber(Node):
    def __init__(self):
        super().__init__('camera_subscriber')
        self.create_subscription(Image, '/zed/zed_node/left/image_rect_color', self.callback, 100)
    
    def callback(self, msg):
        global latest_frame
        latest_frame = bridge.imgmsg_to_cv2(msg, 'bgr8')

def ros_spin():
    rclpy.init()
    node = CameraSubscriber()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

threading.Thread(target=ros_spin, daemon=True).start()

# ---------------- FastAPI + WebRTC ----------------
app = FastAPI()
pcs = set()

class ROSCameraStream(VideoStreamTrack):
    """Track przesyłający obraz z ROS2 do WebRTC."""
    def __init__(self, width=1280, height=720, fps=30):
        super().__init__()
        self.width = width
        self.height = height
        self.fps = fps
        self.frame_duration = 1.0 / fps
    
    async def recv(self):
        global latest_frame
        pts, time_base = await self.next_timestamp()
        
        if latest_frame is None:
            await asyncio.sleep(self.frame_duration)
            raise asyncio.CancelledError()
        
        # Skalowanie obrazu do zadanej rozdzielczości
        resized = cv2.resize(latest_frame, (self.width, self.height))
        
        frame = VideoFrame.from_ndarray(resized, format="bgr24")
        frame.pts = pts
        frame.time_base = time_base
        return frame

@app.post("/offer")
async def offer(request: Request):
    params = await request.json()
    offer = RTCSessionDescription(sdp=params["sdp"], type=params["type"])
    
    pc = RTCPeerConnection()
    pcs.add(pc)
    
    @pc.on("iceconnectionstatechange")
    async def on_state_change():
        if pc.iceConnectionState == "failed":
            await pc.close()
            pcs.discard(pc)
    
    await pc.setRemoteDescription(offer)
    
    # Parametry jakości: rozdzielczość i FPS
    # Opcje: (640, 480, 15), (1280, 720, 30), (1920, 1080, 30)
    video_track = ROSCameraStream(width=1280, height=720, fps=30)
    pc.addTrack(video_track)
    
    answer = await pc.createAnswer()
    await pc.setLocalDescription(answer)
    
    return {"sdp": pc.localDescription.sdp, "type": pc.localDescription.type}

@app.get("/")
def index():
    return HTMLResponse("""
    <html>
    <body>
        <h2>ROS2 WebRTC Stream</h2>
        <video id="v" autoplay playsinline controls style="width:100%; max-width:800px;"></video>
        <script>
            const pc = new RTCPeerConnection();
            const video = document.getElementById("v");
            
            pc.ontrack = (e) => {
                console.log("Track received:", e.track.kind);
                video.srcObject = e.streams[0];
            };
            
            pc.oniceconnectionstatechange = () => {
                console.log("ICE connection state:", pc.iceConnectionState);
            };
            
            (async () => {
                // Klient tworzy offer z receiveonly (bo chce tylko odbierać)
                const offer = await pc.createOffer({
                    offerToReceiveVideo: true,
                    offerToReceiveAudio: false
                });
                await pc.setLocalDescription(offer);
                
                const res = await fetch("/offer", {
                    method: "POST",
                    headers: { "Content-Type": "application/json" },
                    body: JSON.stringify({
                        sdp: pc.localDescription.sdp,
                        type: pc.localDescription.type,
                    }),
                });
                
                const answer = await res.json();
                await pc.setRemoteDescription(answer);
            })();
        </script>
    </body>
    </html>
    """)

if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8000)