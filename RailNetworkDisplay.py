import tkinter as tk
import sys
import time
import numpy as np
import json
from RailNetworkSimulator import RailNetworkSimulator

LOOP_DELAY = 10
MAX_ZOOM_LEVEL = 20
MIN_ZOOM_LEVEL = 1
INITIAL_ZOOM = 5
ZOOM_RATE = 1.1
INITIAL_MAP_OFFSET = [-100,-100]
VEHICLE_SHAPE = [(-4,-4), (0,-8), (4,-4), (4,4), (-4,4)]
STATION_SIZE = 4
BLOCK_LINE_COLOR = "gray"
BLOCK_LINE_WIDTH = 1
ROUTE_LINE_WIDTH = 2
BLOCK_NODE_FILL_COLOR = "gray20"
BLOCK_NODE_OUTLINE_COLOR = "black"
BLOCK_NODE_SIZE = 3
STATION_FILL_COLOR = "black"
STATION_OUTLINE_COLOR = "black"
MAX_CLICK_DISTANCE = 10
HIGHLIGHT_COLOR = "cyan"
CLOCK_FONT = ("Arial", 16, "bold")
STATUS_FONT = ("Arial", 16)


class RailNetworkDisplay:

    def __init__(self, networkFilename):
        if(self.loadNetworkInformation(networkFilename)):
            return
        self.simulator = RailNetworkSimulator(self.networkInfo)
        self.runSimulatorDuration = RailNetworkSimulator.isoTimeToSeconds(self.networkInfo["activeHours"][0])

        self.refreshDisplay = False
        self.fullRedraw = False
        self.isMovingMap = False
        self.selectedObject = ["",[]]
        self.clickLocation = None

        self.mainWindow = tk.Tk()
        self.mainWindow.title(f"Rail Network Display: {self.networkInfo['networkName']}")
        self.setupGUI()
        self.drawAll()

        self.lastTime = time.time()

        self.mainWindow.after(0, self.mainloop)
        self.mainWindow.mainloop()

    def loadNetworkInformation(self, networkFilename):
        # Read in network information from the network file
        try:
            with open(networkFilename, 'r') as networkFile:
                self.networkInfo = json.load(networkFile)
                return 0
        except FileNotFoundError:
            print("Warning: Network file was not found.")
        except PermissionError:
            print("Warning: Could not access network file.")
        except OSError as e:
            print(f"OS error occurred when opening network file: {e}")
        except Exception as e:
            print(f"An unexpected error occurred when opening network file: {e}")
        return 1


    def mainloop(self):
        startTime = time.time()
        deltaTime = startTime - self.lastTime
        if(self.clickLocation != None):
            closestObject, minDistance = self.findClosestObject(self.clickLocation)
            if(minDistance < MAX_CLICK_DISTANCE/self.zoomLevel):
                self.selectedObject = closestObject
                if(self.selectedObject[0] == "station"):
                    print(self.simulator.stationStates[self.selectedObject[1][0]])
                if(self.selectedObject[0] == "vehicle"):
                    print(self.simulator.vehicleStates[self.selectedObject[1][0]])
                self.updateStatusDisplay()
                self.drawHighlight()
            elif self.selectedObject[0] != "":
                self.selectedObject = ["",[]]
                self.updateStatusDisplay()
                self.drawHighlight()
            self.clickLocation = None
        if(self.isMovingMap):
            self.updateMovingMap()
        if(self.runSimulatorDuration > 0):
            self.simulator.runSim_duration(self.runSimulatorDuration)
            self.runSimulatorDuration = 0
        if(self.fullRedraw):
            self.drawAll()
            self.updateClock()
            self.updateStatusDisplay()
            self.fullRedraw = False
            self.refreshDisplay = False
        elif(self.refreshDisplay):
            self.drawVehicles()
            self.updateClock()
            self.updateStatusDisplay()
            self.refreshDisplay = False
        self.mainWindow.after(LOOP_DELAY, self.mainloop)
        self.lastTime = startTime

    def setupGUI(self):
        # Setup widgets
        self.mapCanvas = tk.Canvas(self.mainWindow,width = 1000,height=1000,highlightthickness=1,highlightbackground="black")
        self.mapCanvas.grid(row=0,column=0)
        self.controlPanel = tk.Frame(self.mainWindow)
        self.controlPanel.grid(row=0,column=1,sticky="nesw")
        self.statusDisplay = tk.Frame(self.controlPanel,highlightthickness=1,highlightbackground="black")
        self.statusDisplay.grid(row=0,column=0,sticky="new")
        self.statusDisplayLeft = tk.Label(self.statusDisplay,width=30,justify="right",font=STATUS_FONT)
        self.statusDisplayLeft.grid(row=0,column=0,sticky="nse")
        self.statusDisplayRight = tk.Label(self.statusDisplay,width=30,justify="left",font=STATUS_FONT)
        self.statusDisplayRight.grid(row=0,column=1,sticky="nsw")
        self.inputFrame = tk.Frame(self.controlPanel,highlightthickness=1,highlightbackground="black")
        self.inputFrame.grid(row=1,column=0,sticky="esw")
        tk.Label(self.inputFrame,text="Step Seconds:").grid(row=0,column=0)
        self.updateStep = tk.StringVar()
        self.updateStep.set("600")
        self.updateStepEntry = tk.Entry(self.inputFrame,textvariable=self.updateStep)
        self.updateStepEntry.grid(row=0,column=1)
        self.stepButton = tk.Button(self.inputFrame, text="Step", command=self.runSimulationCallback)
        self.stepButton.grid(row=0,column=2)
        self.saveStateButton = tk.Button(self.inputFrame, text = "Save State", command = lambda: self.simulator.saveSimulatorState(f"savestate.json"))
        self.saveStateButton.grid(row=1,column=0,columnspan=3,sticky="ew")

        self.clockLabel = tk.Label(self.mapCanvas, text="00:00:00", font=CLOCK_FONT, highlightthickness=1,highlightbackground="black")
        self.mapCanvas.create_window(5,5,anchor="nw",window = self.clockLabel)

        # Setup menubar
        self.menubar = tk.Menu(self.mainWindow)
        # View Menu
        self.viewMenu = tk.Menu(self.menubar, tearoff=0)
        self.showVehicles = tk.IntVar()
        self.showVehicles.set(1)
        self.viewMenu.add_checkbutton(label="Show Vehicles", variable=self.showVehicles, command=self.setFullRedraw)
        self.showRoutes = tk.IntVar()
        self.showRoutes.set(1)
        self.viewMenu.add_checkbutton(label="Show Routes", variable=self.showRoutes, command=self.setFullRedraw)
        self.showStations = tk.IntVar()
        self.showStations.set(1)
        self.viewMenu.add_checkbutton(label="Show Stations", variable=self.showStations, command=self.setFullRedraw)
        self.showBlockLines = tk.IntVar()
        self.showBlockLines.set(1)
        self.viewMenu.add_checkbutton(label="Show Block Lines", variable=self.showBlockLines, command=self.setFullRedraw)
        self.showBlockNodes = tk.IntVar()
        self.showBlockNodes.set(0)
        self.viewMenu.add_checkbutton(label="Show Block Nodes", variable=self.showBlockNodes, command=self.setFullRedraw)
        
        # Configure menu ordering
        self.menubar.add_cascade(label="View", menu=self.viewMenu)
        self.mainWindow.config(menu=self.menubar)

        # Setup key/mouse binds
        self.mapCanvas.bind("<Button-2>", self.startMovingMap)
        self.mapCanvas.bind("<ButtonRelease-2>", self.stopMovingMap)
        if sys.platform == "win32":
            self.mapCanvas.bind("<MouseWheel>", self.zoomWindows)
        else:
            self.mapCanvas.bind("<Button-4>", self.zoomLinux)
            self.mapCanvas.bind("<Button-5>", self.zoomLinux)
        self.mainWindow.bind("<Control-c>", self.centerMovingMap)
        self.mapCanvas.bind("<Button-1>", self.handleLeftClick)
        self.mainWindow.bind("<Key-space>", lambda e: self.runSimulationCallback())
        self.mapOffset = INITIAL_MAP_OFFSET
        self.zoomLevel = INITIAL_ZOOM

        # Callback for resizing the window
        self.mainWindow.bind("<Configure>", self.resizeWindow)

    def setFullRedraw(self):
        self.fullRedraw = True

    def startMovingMap(self, event):
        self.mainWindow.focus_set()
        self.isMovingMap = True
        screen_x, screen_y = self.mainWindow.winfo_pointerxy()
        self.lastMouse = (screen_x, screen_y)

    def stopMovingMap(self, event):
        self.isMovingMap = False

    def updateMovingMap(self):
        screen_x, screen_y = self.mainWindow.winfo_pointerxy()
        self.mapOffset[0] -= (screen_x - self.lastMouse[0])/self.zoomLevel
        self.mapOffset[1] -= (screen_y - self.lastMouse[1])/self.zoomLevel
        self.lastMouse = (screen_x, screen_y)
        self.drawAll()

    def zoom(self, scrollDelta, mousePos = (0,0)):
        #update zoom level
        newZoomLevel = self.zoomLevel * (ZOOM_RATE ** scrollDelta)
        newZoomLevel = max(MIN_ZOOM_LEVEL, min(MAX_ZOOM_LEVEL, newZoomLevel))
        
        deltaInvZoom = 1/newZoomLevel-1/self.zoomLevel
        self.mapOffset[0] -= mousePos[0]*deltaInvZoom
        self.mapOffset[1] -= mousePos[1]*deltaInvZoom
        self.zoomLevel = newZoomLevel
        self.drawAll()

    def zoomWindows(self, event):
        self.zoom(event.delta/120, (event.x, event.y))

    def zoomLinux(self, event):
        if(event.num == 4): #Scroll In
            self.zoom(1, (event.x, event.y))
        elif(event.num == 5): #Scroll Out
            self.zoom(-1, (event.x, event.y))
        else:
            self.writeLog(f"Unrecongnized event num in zoomLinux: {event.num}")
            return
    
    def resizeWindow(self, event):
        if event.widget != self.mainWindow:
            return
        highlight = int(self.mapCanvas.cget("highlightthickness"))
        self.mapCanvas.config(width = event.width-self.statusDisplay.winfo_width()-4+highlight*2,\
                                height = event.height-4+highlight*2)

    def centerMovingMap(self, event):
        self.mapOffset = INITIAL_MAP_OFFSET
        self.zoomLevel = INITIAL_ZOOM
        self.drawRoutes()
    
    def handleLeftClick(self, event):
        self.mainWindow.focus_set()
        self.clickLocation = self.canvasPositionToMapLocation([event.x, event.y])

    def findClosestObject(self, checkLocation):
        # Uses taxicab distance
        minDistance = np.inf
        closestObject = ["",[]]
        if self.showVehicles.get():
            for vehicleId in self.simulator.vehicleStates:
                vehicleState = self.simulator.vehicleStates[vehicleId]
                lineName = vehicleState["line"]
                blockId = vehicleState["blockId"]
                nextBlockInfo = self.simulator.getNextBlockOnLine(lineName, vehicleState["routeIndex"], vehicleState["targetStop"], blockId)
                if(nextBlockInfo[2] == None):
                    vehicleLocation = self.simulator.blockInfo[blockId]["location"]
                else:
                    if nextBlockInfo[2]["length"] != 0:
                        percentTraveled = vehicleState["distanceInBlock"]/nextBlockInfo[2]["length"]
                    else:
                        percentTraveled = 0.5
                    startLocation = self.simulator.blockInfo[blockId]["location"]
                    endLocation = self.simulator.blockInfo[nextBlockInfo[2]["blockId"]]["location"]
                    vehicleLocation = [(1-percentTraveled)*startLocation[0]+percentTraveled*endLocation[0],(1-percentTraveled)*startLocation[1]+percentTraveled*endLocation[1]]
                distance = np.abs(checkLocation[0] - vehicleLocation[0]) + np.abs(checkLocation[1] - vehicleLocation[1])
                if distance < minDistance:
                    minDistance = distance
                    closestObject = ["vehicle",[vehicleId]]
        if self.showStations.get():
            for stationName in self.simulator.stationInfo:
                stationLocation = self.simulator.stationInfo[stationName]["location"]
                distance = np.abs(checkLocation[0] - stationLocation[0]) + np.abs(checkLocation[1] - stationLocation[1])
                if distance < minDistance:
                    minDistance = distance
                    closestObject = ["station",[stationName]]
        if self.showBlockNodes.get():
            for blockId in range(len(self.simulator.blockInfo)):
                blockLocation = self.simulator.blockInfo[blockId]["location"]
                distance = np.abs(checkLocation[0] - blockLocation[0]) + np.abs(checkLocation[1] - blockLocation[1])
                if distance < minDistance:
                    minDistance = distance
                    closestObject = ["blockNode",[blockId]]
                
        return closestObject, minDistance

    def drawBlockLines(self):
        self.mapCanvas.delete("blockLine")
        if not self.showBlockLines.get():
            return
        # Draw all block connections in black
        for block in self.simulator.blockInfo:
            blockPosition = self.mapLocationToCanvasPosition(block["location"])
            for connectionWaypointId in block["connections"]:
                connectionBlockId = block["connections"][connectionWaypointId]["blockId"]
                connectionPosition = self.mapLocationToCanvasPosition(self.simulator.blockInfo[connectionBlockId]["location"])
                self.mapCanvas.create_line([blockPosition,connectionPosition], fill = BLOCK_LINE_COLOR, width = BLOCK_LINE_WIDTH, tag="blockLine")

    def drawBlockNodes(self):
        self.mapCanvas.delete("blockNode")
        if not self.showBlockNodes.get():
            return
        for block in self.simulator.blockInfo:
            displayPosition = self.mapLocationToCanvasPosition(block["location"])
            self.mapCanvas.create_oval(displayPosition[0]-BLOCK_NODE_SIZE,displayPosition[1]-BLOCK_NODE_SIZE,displayPosition[0]+BLOCK_NODE_SIZE,displayPosition[1]+BLOCK_NODE_SIZE,fill=BLOCK_NODE_FILL_COLOR,outline=BLOCK_NODE_OUTLINE_COLOR,tag="blockNode")

    def drawRoutes(self):
        self.mapCanvas.delete("route")
        if not self.showRoutes.get():
            return
        for lineName in self.simulator.lineInfo:
            for routeInfo in self.simulator.lineInfo[lineName]["routes"]:
                route = routeInfo["waypoints"]
                adjustedRoute = []

                stopIndex = 0
                waypointId = route[stopIndex]
                blockId = self.simulator.waypointInfo[waypointId]["blockId"]

                while stopIndex < len(route):
                    adjustedRoute.append(self.mapLocationToCanvasPosition(self.simulator.blockInfo[blockId]["location"]))
                    if not waypointId in self.simulator.blockInfo[blockId]["connections"]:
                        stopIndex += 1
                        if stopIndex == len(route):
                            break
                        waypointId = route[stopIndex]

                    blockId = self.simulator.blockInfo[blockId]["connections"][waypointId]["blockId"]

                self.mapCanvas.create_line(adjustedRoute, fill = self.simulator.lineInfo[lineName]["color"], width=ROUTE_LINE_WIDTH, tag="route")


    def drawStations(self):
        self.mapCanvas.delete("station")
        if not self.showStations.get():
            return
        for station in self.simulator.stationInfo:
            stationLocation = self.simulator.stationInfo[station]["location"]
            displayPosition = self.mapLocationToCanvasPosition(stationLocation)
            self.mapCanvas.create_oval(displayPosition[0]-STATION_SIZE,displayPosition[1]-STATION_SIZE,displayPosition[0]+STATION_SIZE,displayPosition[1]+STATION_SIZE,fill=STATION_FILL_COLOR,outline=STATION_OUTLINE_COLOR,tag="station")

    
    def drawVehicles(self):
        self.mapCanvas.delete("vehicle")
        if not self.showVehicles.get():
            return
        for vehicleId in self.simulator.vehicleStates:
            vehicleState = self.simulator.vehicleStates[vehicleId]
            lineName = vehicleState["line"]
            blockId = vehicleState["blockId"]
            nextBlockInfo = self.simulator.getNextBlockOnLine(lineName, vehicleState["routeIndex"], vehicleState["targetStop"], blockId)
            if(nextBlockInfo[2] == None):
                vehicleLocation = self.simulator.blockInfo[blockId]["location"]
                vehicleBearing = 0
            else:
                if nextBlockInfo[2]["length"] != 0:
                    percentTraveled = vehicleState["distanceInBlock"]/nextBlockInfo[2]["length"]
                else:
                    percentTraveled = 0.5
                vehicleBearing = nextBlockInfo[2]["orientation"]
                startLocation = self.simulator.blockInfo[blockId]["location"]
                endLocation = self.simulator.blockInfo[nextBlockInfo[2]["blockId"]]["location"]
                vehicleLocation = [(1-percentTraveled)*startLocation[0]+percentTraveled*endLocation[0],(1-percentTraveled)*startLocation[1]+percentTraveled*endLocation[1]]
            displayPosition = self.mapLocationToCanvasPosition(vehicleLocation)
            
            self.drawVehicleBearing(displayPosition,vehicleBearing,self.simulator.lineInfo[lineName]["color"])
        self.drawHighlight()

    def drawHighlight(self):
        self.mapCanvas.delete("highlight")
        match self.selectedObject[0]:
            case "vehicle":
                if not self.showVehicles.get():
                    self.selectedObject = ["",[]]
                    return
                vehicleId = self.selectedObject[1][0]
                try:
                    vehicleState = self.simulator.vehicleStates[vehicleId]
                    blockId = vehicleState["blockId"]
                    nextBlockInfo = self.simulator.getNextBlockOnLine(vehicleState["line"], vehicleState["routeIndex"], vehicleState["targetStop"], blockId)
                    if(nextBlockInfo[2] == None):
                        vehicleLocation = self.simulator.blockInfo[blockId]["location"]
                        vehicleBearing = 0
                    else:
                        if nextBlockInfo[2]["length"] != 0:
                            percentTraveled = vehicleState["distanceInBlock"]/nextBlockInfo[2]["length"]
                        else:
                            percentTraveled = 0.5
                        vehicleBearing = nextBlockInfo[2]["orientation"]
                        startLocation = self.simulator.blockInfo[blockId]["location"]
                        endLocation = self.simulator.blockInfo[nextBlockInfo[2]["blockId"]]["location"]
                        vehicleLocation = [(1-percentTraveled)*startLocation[0]+percentTraveled*endLocation[0],(1-percentTraveled)*startLocation[1]+percentTraveled*endLocation[1]]
                except KeyError:
                    self.selectedObject = ["",[]]
                    return
                displayPosition = self.mapLocationToCanvasPosition(vehicleLocation)
                self.drawVehicleBearing(displayPosition,vehicleBearing,HIGHLIGHT_COLOR,tag="highlight")
            case "station":
                if not self.showStations.get():
                    self.selectedObject = ["",[]]
                    return
                station = self.selectedObject[1][0]
                try:
                    stationLocation = self.simulator.stationInfo[station]["location"]
                except KeyError:
                    self.selectedObject = ["",[]]
                    return
                displayPosition = self.mapLocationToCanvasPosition(stationLocation)
                self.mapCanvas.create_oval(displayPosition[0]-STATION_SIZE,displayPosition[1]-STATION_SIZE,displayPosition[0]+STATION_SIZE,displayPosition[1]+STATION_SIZE,fill=HIGHLIGHT_COLOR,outline=STATION_OUTLINE_COLOR,tag="highlight")
            case "blockNode":
                if not self.showBlockNodes.get():
                    self.selectedObject = ["",[]]
                    return
                blockId = self.selectedObject[1][0]
                try:
                    blockLocation = self.simulator.blockInfo[blockId]["location"]
                except KeyError:
                    self.selectedObject = ["",[]]
                    return
                displayPosition = self.mapLocationToCanvasPosition(blockLocation)
                self.mapCanvas.create_oval(displayPosition[0]-BLOCK_NODE_SIZE,displayPosition[1]-BLOCK_NODE_SIZE,displayPosition[0]+BLOCK_NODE_SIZE,displayPosition[1]+BLOCK_NODE_SIZE,fill=HIGHLIGHT_COLOR,outline=BLOCK_NODE_OUTLINE_COLOR,tag="highlight")
                
                
            

    def drawVehicleBearing(self, position, bearing, fill, tag="vehicle"):
        adjustedPolygon = [(position[0]+(x*np.cos(bearing)-y*np.sin(bearing)),
                            position[1]+(x*np.sin(bearing)+y*np.cos(bearing)))
                            for (x,y) in VEHICLE_SHAPE]
        self.mapCanvas.create_polygon(adjustedPolygon, fill=fill, outline="black", width=1, tag=tag)

    def drawAll(self):
        self.drawBlockLines()
        self.drawRoutes()
        self.drawBlockNodes()
        self.drawStations()
        self.drawVehicles()
        self.drawHighlight()

    def updateClock(self):
        t = self.simulator.simTime
        seconds = int(t) % 60
        minutes = int(t/60) % 60
        hours = int(t/3600) % 24
        self.clockLabel.config(text=f"{hours:02}:{minutes:02}:{seconds:02}")

    def updateStatusDisplay(self):
        match self.selectedObject[0]:
            case "vehicle":
                vehicleId = self.selectedObject[1][0]
                try:
                    vehicleInfo = self.simulator.vehicleStates[vehicleId]
                except KeyError:
                    self.selectedObject = ["",[]]
                    return
                self.statusDisplayLeft.config(text="""
Vehicle ID:
Line:
Model:
Occupancy:
Speed:
Status:
Target Waypoint:
Block:
                """)
                #print(vehicleInfo["occupants"])
                self.statusDisplayRight.config(text=f"""
{vehicleId}
{vehicleInfo['line']}
{vehicleInfo['model']}
{vehicleInfo['totalOccupants']}
{vehicleInfo['speed']}
{vehicleInfo['nextEvent']}
{self.simulator.lineInfo[vehicleInfo['line']]['routes'][vehicleInfo['routeIndex']]["waypoints"][vehicleInfo['targetStop']]}
{vehicleInfo['blockId']}
                """)
            case "station":
                station = self.selectedObject[1][0]
                try:
                    stationInfo = self.simulator.stationInfo[station]
                    stationState = self.simulator.stationStates[station]
                except KeyError:
                    self.selectedObject = ["",[]]
                    return
                self.statusDisplayLeft.config(text=f"""
Station Name:
Platforms:
Waiting Passengers:
                """)

                self.statusDisplayRight.config(text=f"""
{station}
{len(stationInfo['platforms'])}
{stationState['totalWaiting']}
                """)
                
            case "blockNode":
                blockId = self.selectedObject[1][0]
                try:
                    blockInfo = self.simulator.blockInfo[blockId]
                    blockState = self.simulator.blockStates[blockId]
                except KeyError:
                    self.selectedObject = ["",[]]
                    return
                self.statusDisplayLeft.config(text=f"""
Block ID: 
Vehicle:
Queue:{'\n'.join(['' for waiting in blockState["queue"]])}
""")
                self.statusDisplayRight.config(text=f"""
{blockId}
{blockState['vehicle']}
{'\n'.join([str(vehicleId) for vehicleId in blockState['queue']])}
""")
            case _:
                self.statusDisplayLeft.config(text="")
                self.statusDisplayRight.config(text="")
        
    def canvasPositionToMapLocation(self, position):
        location = (position[0]/self.zoomLevel + self.mapOffset[0],
                    position[1]/self.zoomLevel + self.mapOffset[1])
        return location

    def mapLocationToCanvasPosition(self, location):
        position = ((location[0] - self.mapOffset[0])*self.zoomLevel,
                    (location[1] - self.mapOffset[1])*self.zoomLevel)
        return position

    def runSimulationCallback(self):
        self.runSimulatorDuration = float(self.updateStep.get())
        self.refreshDisplay = True

if __name__ == "__main__":
    rns = RailNetworkDisplay("GreenLines.json")
