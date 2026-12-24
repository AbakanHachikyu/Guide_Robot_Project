import math,unittest
from control import Controller,Detection
class Tests(unittest.TestCase):
    def setUp(self):self.c=Controller();self.t=0.;self.yaw=0.
    def step(self,ds=None,ranges=None,yaw=None):
        self.t+=.1
        self.c.on_scan(ranges or [5.]*360,-math.pi,math.pi/180,.1,8.,self.t)
        self.c.on_odom(self.yaw if yaw is None else yaw,self.t)
        self.c.on_image(ds or [],640,self.t)
        return self.c.step(self.t)
    def test_follow_and_confidence(self):
        d=Detection(250,110,350,330,.7)
        a=self.step([d]); self.assertEqual(a.state,'FOLLOW');self.assertGreater(a.v,0.);self.assertGreater(a.w,0.)
        d=Detection(250,110,350,330,.5)
        self.assertEqual(self.step([d]).state,'LOST_STOP')
    def test_near_target(self):
        c=self.step([Detection(240,10,400,460,.8)])
        self.assertEqual(c.v,0.)
    def test_avoidance(self):
        d=Detection(280,100,360,300,.8)
        r=[5.]*360; r[170:190]=[.45]*20
        c=self.step([d],r)
        self.assertEqual(c.state,'AVOID');self.assertEqual(c.v,0.);self.assertNotEqual(c.w,0.)
        c=self.step([d],[.43]*360)
        self.assertEqual(c.state,'BLOCKED');self.assertEqual((c.v,c.w),(0.,0.))
    def test_reacquire(self):
        d=Detection(280,100,360,300,.8)
        self.step([d]);self.assertEqual(self.step().state,'LOST_STOP')
        for _ in range(10):s=self.step()
        self.assertEqual(s.state,'SEARCH')
        self.assertEqual(self.step([d]).state,'FOLLOW')
    def test_measured_full_circle_and_latch(self):
        self.step([Detection(280,100,360,300,.8)])
        for _ in range(12):s=self.step()
        self.assertEqual(s.state,'SEARCH')
        for i in range(201):
            self.yaw=math.atan2(math.sin(i*.033),math.cos(i*.033))
            c=self.step()
            if c.state=='ERROR':break
        self.assertEqual(c.state,'ERROR');self.assertEqual((c.v,c.w),(0.,0.))
        self.assertGreaterEqual(self.c.search_angle,2*math.pi)
        self.assertEqual(self.step([Detection(280,100,360,300,.8)]).state,'ERROR')
    def test_stale(self):
        self.step([Detection(280,100,360,300,.8)])
        a=self.c.step(self.t+3)
        self.assertEqual(a.state,'WAIT');self.assertEqual((a.v,a.w),(0.,0.))
if __name__=='__main__':unittest.main(verbosity=2)
