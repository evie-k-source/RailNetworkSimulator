from DES_Simulator import DES_Simulator
import json
import math
import random

# All units are SI derived
MOTOR_EFFICIENCY_FACTOR = 0.82
HUMAN_MASS = 84
#DEFAULT_MAX_SPEED = 17.8816 # 17.8816 m/s = 40 mph
DEFAULT_MAX_SPEED = 11.176 # 11.176 m/s = 25 mph
ARRIVAL_RATE_STANDARD_DEVIATION = 0.05

class RailNetworkSimulator(DES_Simulator):
    
    # Data structures

    # vehicleStates - dictionary indexed by vehicleStates[lineName][vehicleId] - entries are dictionaries with information about a specific vehicle (capacity, occupancy, speed, location)
    # blockStates - list of rail segments between platforms with signal blocks, each platform also contains a signal block
    # stationInfo - dictionary of stations
    # platformStates - dictionary 
    # waypointInfo - only contains signal block reservation

    # @param: networkFilename: str - filename of the json file containing information on the rail network to be simulated
    #                                contained information includes: station names, arrival rates, service lines, station connection information, signalling information
    def __init__(self, networkInfo: dict):
        super().__init__("Rail_Simulator")
        self.initState = []
        self.eventCallbacks = {
            "originateVehicle": self.event_originateVehicle,
            "arriveAtEOL": self.event_arriveAtEOL,
            "arriveAtPlatform": self.event_arriveAtPlatform,
            "departPlatform": self.event_departPlatform,
            "moveToNextBlock": self.event_moveToNextBlock,
            "stopAtSignal": self.event_stopAtSignal,
            "continueAtStreetSignal": self.event_continueAtStreetSignal
        }
        self.networkInfo = networkInfo.copy()
        
        activeHours = [self.isoTimeToSeconds(self.networkInfo["activeHours"][0]), self.isoTimeToSeconds(self.networkInfo["activeHours"][1])]
        if(activeHours[0] < 0 or activeHours[1] < 0):
            return
        if activeHours[1] < activeHours[0]:
            activeHours[1] += 86400
        self.networkInfo["activeHours"] = activeHours
        
        self.blockInfo = []
        self.waypointInfo = {}
        self.stationInfo = {}
        for station in self.networkInfo["stations"]:
            self.stationInfo[station["name"]] = station
            platformDict = {}
            for platform in station["platforms"]:
                platform["blockId"] = len(self.blockInfo)
                self.waypointInfo[platform["waypointId"]] = {"blockId": len(self.blockInfo)}

                blockLocation = [station["location"][0] + platform["offset"][0], station["location"][1] + platform["offset"][1]]
                self.blockInfo.append({"type": "platform", "station": station["name"], "platform": platform["name"], "maxSpeed": DEFAULT_MAX_SPEED, "location": blockLocation,"connections": {}})

                platformDict[platform["name"]] = platform
            self.stationInfo[station["name"]]["platforms"] = platformDict

        for waypoint in self.networkInfo["waypoints"]:
            self.waypointInfo[waypoint["waypointId"]] = waypoint
            self.waypointInfo[waypoint["waypointId"]]["blockId"] = len(self.blockInfo)
            self.blockInfo.append({"type": "waypoint", "waypointId": waypoint["waypointId"], "maxSpeed": DEFAULT_MAX_SPEED, "location": waypoint["location"], "connections": {}})

        # Create intermediate blocks and stitch together connections
        for waypointId in self.waypointInfo:
            block = self.blockInfo[self.waypointInfo[waypointId]["blockId"]]
            if block["type"] == "platform":
                stationName = block["station"]
                platformName = block["platform"]
                connections = self.stationInfo[stationName]["platforms"][platformName]["connections"]
            elif block["type"] == "waypoint":
                connections = self.waypointInfo[waypointId]["connections"]
            for connection in connections:
                currentBlockId = self.waypointInfo[waypointId]["blockId"]
                endingBlockId = self.waypointInfo[connection["waypoint"]]["blockId"]
                startingLocation = self.blockInfo[currentBlockId]["location"]
                endingLocation = self.blockInfo[endingBlockId]["location"]
                totalDistance = sum([block["length"] for block in connection["blocks"]])
                travelDirection = math.atan2(endingLocation[0]-startingLocation[0], startingLocation[1]-endingLocation[1])
                partialDistance = 0
                blockIndex = 0
                # Add intermediate blocks to the blockInfo list and connect intermediate blocks together
                while blockIndex < len(connection["blocks"])-1:
                    newBlockId = len(self.blockInfo)
                    self.blockInfo[currentBlockId]["connections"][connection["waypoint"]] = {"blockId": newBlockId, "length": connection["blocks"][blockIndex]["length"], "maxSpeed": connection["blocks"][blockIndex]["maxSpeed"], "signalType": connection["blocks"][blockIndex]["type"], "orientation": travelDirection}
                    partialDistance += connection["blocks"][blockIndex]["length"]
                    if totalDistance > 0:
                        travelPercentage = partialDistance / totalDistance
                    else:
                        travelPercentage = 0
                    newBlockLocation = [startingLocation[0] * (1-travelPercentage) + endingLocation[0] * travelPercentage,
                                        startingLocation[1] * (1-travelPercentage) + endingLocation[1] * travelPercentage]
                    self.blockInfo.append({"type": "intermediate", "location": newBlockLocation, "connections": {}})
                    
                    currentBlockId = newBlockId
                    blockIndex += 1

                # Connect the last intermediate block (or starting block if there is only one blockLength) to the ending block
                blockIndex = -1
                self.blockInfo[currentBlockId]["connections"][connection["waypoint"]] = {"blockId": endingBlockId, "length": connection["blocks"][blockIndex]["length"], "maxSpeed": connection["blocks"][blockIndex]["maxSpeed"], "signalType": connection["blocks"][blockIndex]["type"], "orientation": travelDirection}
        
        # Import vehicle info
        self.vehicleInfo = {}
        for vehicle in self.networkInfo["vehicles"]:
            self.vehicleInfo[vehicle["model"]] = vehicle
            self.vehicleInfo[vehicle["model"]]["efficiencyAdjustedPower"] = vehicle["totalEngineWatts"]*MOTOR_EFFICIENCY_FACTOR

        # Build the lineInfo and setup the vehicleStates dict for when vehicles are added to the lines
        self.lineInfo = {}
        self.vehicleStates = {}
        for line in self.networkInfo["lines"]:
            self.lineInfo[line["name"]] = line
            self.lineInfo[line["name"]]["stationsOnLine"] = []
            for route in line["routes"]:
                for waypoint in route["waypoints"]:
                    block = self.blockInfo[self.waypointInfo[waypoint]["blockId"]]
                    if block["type"] == "station":
                        self.lineInfo[line["name"]]["stationsOnLine"].append(block["station"])
            firstOrigination = self.isoTimeToSeconds(self.lineInfo[line["name"]]["firstOrigination"])
            lastOrigination = self.isoTimeToSeconds(self.lineInfo[line["name"]]["lastOrigination"])
            if firstOrigination < 0 or lastOrigination < 0:
                return
            if lastOrigination < firstOrigination:
                lastOrigination += 86400
            
            self.lineInfo[line["name"]]["firstOrigination"] = firstOrigination
            self.lineInfo[line["name"]]["lastOrigination"] = lastOrigination

        # Build list of which line to take from each station to any other station
        stationOnRoutes = dict([(station, []) for station in self.stationInfo])
        self.stationDirections = {}
        for fromStation in self.stationInfo:
            self.stationDirections[fromStation] = {}
            for toStation in self.stationInfo:
                if fromStation == toStation:
                    continue
                self.stationDirections[fromStation][toStation] = {"direction": None, "routes": []}
        #self.stationDirections = dict([(station, stationOnRoutes.copy()) for station in self.stationInfo])
        for lineName in self.lineInfo: # First pass
            for routeIndex in range(len(self.lineInfo[lineName]["routes"])):
                for fromStopIndex in range(len(self.lineInfo[lineName]["routes"][routeIndex]["waypoints"])):
                    fromPlatform = self.lineInfo[lineName]["routes"][routeIndex]["waypoints"][fromStopIndex]
                    fromBlock = self.blockInfo[self.waypointInfo[fromPlatform]["blockId"]]
                    if fromBlock["type"] != "platform":
                        continue
                    fromStation = fromBlock["station"]
                    stationOnRoutes[fromStation].append((lineName, routeIndex))
                    for toStopIndex in range(fromStopIndex+1,len(self.lineInfo[lineName]["routes"][routeIndex]["waypoints"])):
                        toPlatform = self.lineInfo[lineName]["routes"][routeIndex]["waypoints"][toStopIndex]
                        toBlock = self.blockInfo[self.waypointInfo[toPlatform]["blockId"]]
                        if toBlock["type"] != "platform":
                            continue
                        toStation = toBlock["station"]
                        self.stationDirections[fromStation][toStation]["routes"].append((lineName, routeIndex))
                        self.stationDirections[fromStation][toStation]["direction"] = self.lineInfo[lineName]["routes"][routeIndex]["direction"]
        for fromStation in self.stationDirections: # Second pass
            for toStation in self.stationDirections[fromStation]:
                if len(self.stationDirections[fromStation][toStation]["routes"]) != 0: # Connection already found
                    continue
                # Need to find connecting station on the same line
                for intersectingStation in self.stationDirections[fromStation]:
                    if intersectingStation == toStation:
                        continue
                    if len(self.stationDirections[fromStation][intersectingStation]["routes"]) == 0:
                        continue
                    if len(self.stationDirections[intersectingStation][toStation]["routes"]) == 0:
                        continue
                    for connectingRoute in self.stationDirections[fromStation][intersectingStation]["routes"]:
                        if not connectingRoute in self.stationDirections[fromStation][toStation]["routes"]:
                            self.stationDirections[fromStation][toStation]["routes"].append(connectingRoute)
                            self.stationDirections[fromStation][toStation]["direction"] = self.stationDirections[fromStation][intersectingStation]["direction"]
        
        for fromStation in self.stationDirections:
            self.stationInfo[fromStation]["stationDirections"] = {"westbound":[],"eastbound":[]}
            for toStation in self.stationDirections[fromStation]:
                self.stationInfo[fromStation]["stationDirections"][self.stationDirections[fromStation][toStation]["direction"]].append(toStation)

        self.reset()


    def reset(self):
        super().reset()

        self.vehicleStates = {}
        self.lineStates = {}
        # Add first originateVehicle events for each line
        for line in self.lineInfo:
            self.lineStates[line] = {"totalPassengerCount": 0, "totalPassengerTime": 0, "finalVehicleStates": {}}
            self.addEvent(self.lineInfo[line]["firstOrigination"], "originateVehicle", [line])
        
        # Reset station states to have 0 passengers
        self.stationStates = {}
        for stationName in self.stationInfo:
            self.stationStates[stationName] = {"waiting":{}, "totalWaiting": 0, "timeOfLastUpdate":self.networkInfo["activeHours"][0], "passengersServed": 0, "totalWaitingTime": 0, "transferCount": 0}
            for toStation in self.stationDirections[stationName]:
                self.stationStates[stationName]["waiting"][toStation] = 0

        # Reset block States
        self.blockStates = [{"vehicle": None, "queue": []} for i in range(len(self.blockInfo))]
        self.eventSchedule.sort()

    def runSim_duration(self, duration: float):
        super().runSim_duration(duration)
        for vehicleId in self.vehicleStates:
            self.updateVehicleDynamics(vehicleId)

    def event_originateVehicle(self, deltaTime: float, line: str):
        # Add the next vehicle start to the queue if not at end of day
        if(self.lineInfo[line]["lastOrigination"] < self.simTime):
            return
        self.addEvent(self.lineInfo[line]["originationFrequency"], "originateVehicle", [line])

        # Add new vehicle
        vehicleId = self.eventCount["originateVehicle"]
        currentRoute = 0
        currentStop = 0
        originatingStop = self.lineInfo[line]["routes"][currentRoute]["waypoints"][currentStop]
        blockId = self.waypointInfo[originatingStop]["blockId"]
        if self.blockStates[blockId]["vehicle"] != None:
            # Missed add
            return
        self.vehicleStates[vehicleId] = {
                "startTime": self.simTime,
                "line": line,
                "model": self.lineInfo[line]["vehicleModel"],
                "occupants": dict([(station, 0) for station in self.stationInfo]),
                "totalOccupants": 0,
                "speed": 0,
                "blockId": blockId,
                "distanceInBlock": 0,
                "routeIndex": currentRoute,
                "targetStop": currentStop+1,
                "timeOfLastUpdate": self.simTime,
                "nextEvent": None,
                "passengersServed": 0,
                "passengerTime": 0,
                "timeOfLastPassengerUpdate": self.simTime
        }
        self.blockStates[blockId]["vehicle"] = vehicleId

        self.addNextVehicleEvent(vehicleId)


    def event_moveToNextBlock(self, deltaTime: float, vehicleId: int):
        vehicleState = self.vehicleStates[vehicleId]
        currentBlock = vehicleState["blockId"]
        nextBlockInfo = self.getNextBlockOnLine(vehicleState["line"], vehicleState["routeIndex"], vehicleState["targetStop"], currentBlock)
        if(nextBlockInfo[0] != None):
            [vehicleState["routeIndex"],vehicleState["targetStop"],_] = self.getNextBlockOnLine(vehicleState["line"], nextBlockInfo[0], nextBlockInfo[1], nextBlockInfo[2]["blockId"])
        else:
            vehicleState["routeIndex"] = nextBlockInfo[0]
            vehicleState["targetStop"] = nextBlockInfo[1]
        vehicleState["blockId"] = nextBlockInfo[2]["blockId"]
        self.updateVehicleDynamics(vehicleId, nextBlockInfo)
        self.blockStates[currentBlock]["vehicle"] = None
        self.blockStates[vehicleState["blockId"]]["queue"].pop(0)
        self.blockStates[vehicleState["blockId"]]["vehicle"] = vehicleId
        vehicleState["distanceInBlock"] = 0
        
        # Tell first train in queue that they can now move through their signal
        if len(self.blockStates[currentBlock]["queue"]) > 0:
            queueVehicle = self.blockStates[currentBlock]["queue"][0]
            self.updateVehicleDynamics(queueVehicle)
            timeToSignal = self.getTimeToSignal(vehicleId, False)
            self.removeEventFromSchedule(self.vehicleStates[vehicleId]["nextEvent"], [queueVehicle])
            self.addEvent(timeToSignal, "moveToNextBlock", [queueVehicle])
            vehicleState["nextEvent"] = "moveToNextBlock"
        self.addNextVehicleEvent(vehicleId)

    def event_arriveAtEOL(self, deltaTime: float, vehicleId: int):
        self.blockStates[self.vehicleStates[vehicleId]["blockId"]]["vehicle"] = None
        passengerTime = self.vehicleStates[vehicleId]["passengerTime"]
        passengersServed = self.vehicleStates[vehicleId]["passengersServed"]
        lineState = self.lineStates[self.vehicleStates[vehicleId]["line"]]
        lineState["totalPassengerTime"] += passengerTime
        lineState["totalPassengerCount"] += passengersServed
        lineState["finalVehicleStates"][vehicleId] = {"startTime": self.vehicleStates[vehicleId]["startTime"], "stopTime": self.simTime, "passengerTime": passengerTime, "passengersServed": passengersServed, "averageTime": passengerTime / passengersServed}
        del self.vehicleStates[vehicleId]

    def event_arriveAtPlatform(self, deltaTime: float, vehicleId: int):
        # Stop the vehicle at the end of the block
        vehicleState = self.vehicleStates[vehicleId]
        nextBlockInfo = self.getNextBlockOnLine(vehicleState["line"], vehicleState["routeIndex"], vehicleState["targetStop"], vehicleState["blockId"])
        vehicleState["speed"] = 0
        vehicleState["distanceInBlock"] = nextBlockInfo[2]["length"] # At end of block
        vehicleState["timeOfLastUpdate"] = self.simTime
        self.updatePassengerTime(vehicleId)

        # NOTE: Constants for timeToDeparture are from Transportation Research Record No 1361: Dwell Time Relationships for Light Rail Systems
        vehicleWaypoint = self.lineInfo[vehicleState["line"]]["routes"][vehicleState["routeIndex"]]["waypoints"][vehicleState["targetStop"]]
        vehicleBlock = self.blockInfo[self.waypointInfo[vehicleWaypoint]["blockId"]]
        if vehicleBlock["type"] == "platform":
            vehicleStation = vehicleBlock["station"]
        else:
            if self.blockInfo[nextBlockInfo[2]["blockId"]]["type"] == "platform":
                vehicleStation = self.blockInfo[nextBlockInfo[2]["blockId"]]["station"]
            else:
                print(f"ERROR: station name not found when arriving at platform with waypoint: {vehicleWaypoint}")
        self.updateWaitingPassengers(vehicleStation)
        stationState = self.stationStates[vehicleStation]
        # The equations for dwell time (timeToDeparture) are C2a & C2b from "Dwell Time Relationships for Light Rail Systems.” Transportation Research Record, no. 1361
        # get alighting passengers including transfers
        routeKey = (vehicleState["line"], nextBlockInfo[0])
        transferPassengers = 0
        for destinationStation in self.stationDirections[vehicleStation]:
            if not routeKey in self.stationDirections[vehicleStation][destinationStation]["routes"]:
                stationState["waiting"][destinationStation] += vehicleState["occupants"][destinationStation]
                transferPassengers += vehicleState["occupants"][destinationStation]
                vehicleState["occupants"][destinationStation] = 0
        stationState["totalWaiting"] += transferPassengers
        stationState["transferCount"] += transferPassengers
        alightingPassengers = transferPassengers + vehicleState["occupants"][vehicleStation]
        vehicleState["passengersServed"] += alightingPassengers
        boardingPassengers = 0
        for destinationStation in self.stationDirections[vehicleStation]:
            if routeKey in self.stationDirections[vehicleStation][destinationStation]["routes"]:
                # FIXME: missed passengers should be randomly selected from boarding group
                deltaPassengers = max(min(self.vehicleInfo[vehicleState["model"]]["totalCapacity"] - boardingPassengers + alightingPassengers, stationState["waiting"][destinationStation]), 0)
                vehicleState["occupants"][destinationStation] += deltaPassengers
                boardingPassengers += deltaPassengers
                stationState["waiting"][destinationStation] -= deltaPassengers
        stationState["totalWaiting"] -= boardingPassengers
        stationState["passengersServed"] += boardingPassengers
        arrivingStandees = max(vehicleState["totalOccupants"] - self.vehicleInfo[vehicleState["model"]]["seatedCapacity"], 0)
        if alightingPassengers >= boardingPassengers:
            timeToDeparture = 15.00 + 0.43*alightingPassengers + 0.037*arrivingStandees
        else:
            timeToDeparture = 9.90 + 0.41*boardingPassengers + 0.60*alightingPassengers + 0.01*arrivingStandees

        vehicleState["totalOccupants"] += boardingPassengers-alightingPassengers
        vehicleState["occupants"][vehicleStation] = 0
        self.addEvent(timeToDeparture, "departPlatform", [vehicleId])
        vehicleState["nextEvent"] = "departPlatform"
    
    def event_departPlatform(self, deltaTime: float, vehicleId: int):
        # can only actually depart if the next block is available, otherwise we wait
        vehicleState = self.vehicleStates[vehicleId]
        vehicleState["timeOfLastUpdate"] = self.simTime
        self.updatePassengerTime(vehicleId)
        self.addNextVehicleEvent(vehicleId, departingPlatform = True)

    def event_stopAtSignal(self, deltaTime: float, vehicleId: int):
        # Just need to update vehicle position information
        # This event is interrupted if the next block empties and this vehicle is at the front of the queue
        # Don't add event to schedule, next event is added when vehicle leaves next block
        if not vehicleId in self.vehicleStates:
            return
        vehicleState = self.vehicleStates[vehicleId]
        nextBlockInfo = self.getNextBlockOnLine(vehicleState["line"], vehicleState["routeIndex"], vehicleState["targetStop"], vehicleState["blockId"])
        vehicleState["speed"] = 0
        vehicleState["distanceInBlock"] = nextBlockInfo[2]["length"] # At end of block
        vehicleState["timeOfLastUpdate"] = self.simTime
        vehicleState["nextEvent"] = None

    def event_continueAtStreetSignal(self, deltaTime: float, vehicleId: int):
        vehicleState = self.vehicleStates[vehicleId]
        vehicleState["timeOfLastUpdate"] = self.simTime
        self.addNextVehicleEvent(vehicleId, streetSignalContinue = True)

    def updatePassengerTime(self, vehicleId: int):
        # Used to track average time on train
        vehicleState = self.vehicleStates[vehicleId]
        vehicleState["passengerTime"] += vehicleState["totalOccupants"]*(self.simTime-vehicleState["timeOfLastPassengerUpdate"])
        vehicleState["timeOfLastPassengerUpdate"] = self.simTime

    # Get the next block on the given line based on the current waypoint that is being targeted and returns
    # the route and stop indices and the connection information from the input blockId to the target waypoint
    def getNextBlockOnLine(self, line: str, routeIndex: int, stopIndex: int, blockId: int):
        if routeIndex == None or stopIndex == None:
            return [None, None, None]
        route = self.lineInfo[line]["routes"][routeIndex]["waypoints"]
        waypointId = route[stopIndex]
        if not waypointId in self.blockInfo[blockId]["connections"]: # Not in intermediate block
            if stopIndex == len(route)-1:
                # Check next route
                if routeIndex == len(self.lineInfo[line]["routes"])-1:
                    # End of the line
                    return [None, None, None]
                routeIndex += 1
                route = self.lineInfo[line]["routes"][routeIndex]["waypoints"]
                stopIndex = 0
            else:
                stopIndex += 1
            waypointId = route[stopIndex]
        nextBlockConnection = self.blockInfo[blockId]["connections"][waypointId]
        return [routeIndex, stopIndex, nextBlockConnection]

    # Update the vehicle speed and distanceInBlock to bring the timeSinceLastUpdate up to the current simTime
    def updateVehicleDynamics(self, vehicleId: int, nextBlockInfo: list = None):
        vehicleState = self.vehicleStates[vehicleId]
        if vehicleState["nextEvent"] == "departPlatform" or vehicleState["nextEvent"] == None:
            vehicleState["timeOfLastUpdate"] = self.simTime
            return
        vehicleInfo = self.vehicleInfo[self.vehicleStates[vehicleId]["model"]]
        isStoppingAtSignal = (vehicleState["nextEvent"] == "arriveAtPlatform" or vehicleState["nextEvent"] == "stopAtSignal")
        deltaTime = self.simTime - vehicleState["timeOfLastUpdate"]

        if nextBlockInfo == None:
            nextBlockInfo = self.getNextBlockOnLine(vehicleState["line"], vehicleState["routeIndex"], vehicleState["targetStop"], vehicleState["blockId"])
        maxSpeed = nextBlockInfo[2]["maxSpeed"]
        initialSpeed = vehicleState["speed"]
        speedAtSignal = 0 if isStoppingAtSignal else nextBlockInfo[2]["maxSpeed"]
        speedAtSignal = speedAtSignal if speedAtSignal < maxSpeed else maxSpeed
        travelDistance = nextBlockInfo[2]["length"] - vehicleState["distanceInBlock"]
        
        # Acceleration Step
        mass = vehicleInfo["mass"] + vehicleState["totalOccupants"]*HUMAN_MASS
        k = mass/vehicleInfo["efficiencyAdjustedPower"]
        maxSpeedAdjustSquared = k*maxSpeed*maxSpeed
        initialSpeedAdjustSquared = k*initialSpeed*initialSpeed
        distanceToAccelerate = (maxSpeedAdjustSquared*maxSpeed-initialSpeedAdjustSquared*initialSpeed)/3
        timeToAccelerate = (maxSpeedAdjustSquared-initialSpeedAdjustSquared)/2
        if distanceToAccelerate > travelDistance and initialSpeed < speedAtSignal:
            # Can only accelerate before signal
            speedAtSignal = math.cbrt(3*travelDistance/k+initialSpeed*initialSpeed*initialSpeed)
            timeToAccelerate = (k*speedAtSignal*speedAtSignal-initialSpeedAdjustSquared)/2
            finalSpeed = math.sqrt(2*deltaTime/k+initialSpeed*initialSpeed)
            distanceToAccelerate = k*(finalSpeed*finalSpeed*finalSpeed-initialSpeed*initialSpeed*initialSpeed)/3
            vehicleState["speed"] = finalSpeed
            vehicleState["distanceInBlock"] += distanceToAccelerate
            vehicleState["timeOfLastUpdate"] = self.simTime
            return
        
        # Braking Step
        # NOTE: Uses regenerative braking with the generated watts equalling the efficiency Adjusted Power
        speedAtSignalAdjustSquared = k*speedAtSignal*speedAtSignal
        brakingDistance = (maxSpeedAdjustSquared*maxSpeed-speedAtSignalAdjustSquared*speedAtSignal)/3
        brakingTime = (maxSpeedAdjustSquared-speedAtSignalAdjustSquared)/2

        maxSpeedDistance = travelDistance - distanceToAccelerate - brakingDistance
        if maxSpeedDistance < 0:
            # Can only partially accelerate before braking
            maxSpeed = math.cbrt(((3*travelDistance/k)+initialSpeed*initialSpeed*initialSpeed+speedAtSignal*speedAtSignal*speedAtSignal)/2)
            maxSpeedAdjustSquared = k*maxSpeed*maxSpeed
            timeToAccelerate = (maxSpeedAdjustSquared-initialSpeedAdjustSquared)/2
            distanceToAccelerate = (maxSpeedAdjustSquared*maxSpeed-initialSpeedAdjustSquared*initialSpeed)/3
            if deltaTime < timeToAccelerate:
                # Update into partial acceleration
                finalSpeed = math.sqrt(2*deltaTime/k+initialSpeed*initialSpeed)
                distanceToAccelerate = k*(finalSpeed*finalSpeed*finalSpeed-initialSpeed*initialSpeed*initialSpeed)/3
                vehicleState["speed"] = finalSpeed
                vehicleState["distanceInBlock"] += distanceToAccelerate
            else:
                # Update into partial braking
                brakingTime = deltaTime - timeToAccelerate
                finalSpeed = math.sqrt(max(-2*brakingTime/k+maxSpeed*maxSpeed, 0))
                brakingDistance = k*(maxSpeed*maxSpeed*maxSpeed-finalSpeed*finalSpeed*finalSpeed)/3
                vehicleState["speed"] = finalSpeed
                vehicleState["distanceInBlock"] += brakingDistance + distanceToAccelerate
                
        else:
            # Max Speed Step
            maxSpeedTime = maxSpeedDistance / maxSpeed
            if deltaTime < timeToAccelerate:
                # Update into partial acceleration
                finalSpeed = math.sqrt(2*deltaTime/k+initialSpeed*initialSpeed)
                distanceToAccelerate = k*(finalSpeed*finalSpeed*finalSpeed-initialSpeed*initialSpeed*initialSpeed)/3
                vehicleState["speed"] = finalSpeed
                vehicleState["distanceInBlock"] += distanceToAccelerate
            elif deltaTime < timeToAccelerate + maxSpeedTime:
                # Update into max speed step
                maxSpeedDistance = maxSpeed * (deltaTime - timeToAccelerate)
                vehicleState["speed"] = maxSpeed
                vehicleState["distanceInBlock"] += maxSpeedDistance + distanceToAccelerate
            else:
                # Update into partial braking
                brakingTime = deltaTime - timeToAccelerate - maxSpeedTime
                finalSpeed = math.sqrt(max(-2*brakingTime/k+maxSpeed*maxSpeed, 0))
                brakingDistance = k*(maxSpeed*maxSpeed*maxSpeed-finalSpeed*finalSpeed*finalSpeed)/3
                vehicleState["speed"] = finalSpeed
                vehicleState["distanceInBlock"] += brakingDistance + maxSpeedDistance + distanceToAccelerate

        vehicleState["timeOfLastUpdate"] = self.simTime

    def updateWaitingPassengers(self, stationName):
        stationState = self.stationStates[stationName]
        stationInfo = self.stationInfo[stationName]
        while stationState["timeOfLastUpdate"] < self.simTime:
            sampleHour = int(stationState["timeOfLastUpdate"]/3600)
            updateUntil = min(self.simTime, (sampleHour+1)*3600)
            deltaTime = updateUntil - stationState["timeOfLastUpdate"]
            stationState["timeOfLastUpdate"] = updateUntil
            sampleHour %= 24

            stationState["totalWaitingTime"] += deltaTime*stationState["totalWaiting"]

            onRateEastbound = stationInfo["passengerData"]["averageOn"]["eastbound"][sampleHour]
            onRateWestbound = stationInfo["passengerData"]["averageOn"]["westbound"][sampleHour]
            randomOnVal = 1+random.gauss(0,ARRIVAL_RATE_STANDARD_DEVIATION)
            if randomOnVal <= 0:
                continue
            eastboundCount = round(randomOnVal*onRateEastbound*deltaTime/3600)
            westboundCount = round(randomOnVal*onRateWestbound*deltaTime/3600)
            
            stationState["totalWaitingTime"] += deltaTime*(eastboundCount + westboundCount)/2
            eastboundOffRates = []
            westboundOffRates = []
            if eastboundCount > 0:
                for eastStation in stationInfo["stationDirections"]["eastbound"]:
                    eastboundOffRates.append(self.stationInfo[eastStation]["passengerData"]["averageOff"]["eastbound"][sampleHour])
            if westboundCount > 0:
                for westStation in stationInfo["stationDirections"]["westbound"]:
                    westboundOffRates.append(self.stationInfo[westStation]["passengerData"]["averageOff"]["westbound"][sampleHour])
            
            # NOTE: This uses the off rates at every other station to determine where passengers are going in proportion to that split into whether the destination is the east or west
            if len(eastboundOffRates) > 1:
                try:
                    eastboundPassengers = random.choices(list(range(len(eastboundOffRates))), weights = eastboundOffRates, k=eastboundCount)
                except ValueError:
                    eastboundPassengers = []
            elif len(eastboundOffRates) == 1:
                eastboundPassengers = [0]*eastboundCount
            else:
                eastboundPassengers = []
            if len(westboundOffRates) > 1:
                try:
                    westboundPassengers = random.choices(list(range(len(westboundOffRates))), weights = westboundOffRates, k=westboundCount)
                except ValueError:
                    westboundPassengers = []
            elif len(westboundOffRates) == 1:
                westboundPassengers = [0]*westboundCount
            else:
                westboundPassengers = []

            for passenger in eastboundPassengers:
                stationState["waiting"][stationInfo["stationDirections"]["eastbound"][passenger]] += 1
            for passenger in westboundPassengers:
                stationState["waiting"][stationInfo["stationDirections"]["westbound"][passenger]] += 1
            stationState["totalWaiting"] += eastboundCount + westboundCount

    def getTimeToSignal(self, vehicleId: int, isStoppingAtSignal: bool, nextBlockInfo: list = None):
        vehicleState = self.vehicleStates[vehicleId]
        vehicleInfo = self.vehicleInfo[self.vehicleStates[vehicleId]["model"]]
        if nextBlockInfo == None:
            nextBlockInfo = self.getNextBlockOnLine(vehicleState["line"], vehicleState["routeIndex"], vehicleState["targetStop"], vehicleState["blockId"])
        if nextBlockInfo[2] == None:
            return 0
        maxSpeed = nextBlockInfo[2]["maxSpeed"]
        initialSpeed = vehicleState["speed"]
        if nextBlockInfo[0] != None:
            speedAtSignal = 0 if isStoppingAtSignal else nextBlockInfo[2]["maxSpeed"]
            speedAtSignal = speedAtSignal if speedAtSignal < maxSpeed else maxSpeed
            travelDistance = nextBlockInfo[2]["length"] - vehicleState["distanceInBlock"]
        else:
            speedAtSignal = 0 if isStoppingAtSignal else DEFAULT_MAX_SPEED
            speedAtSignal = speedAtSignal if speedAtSignal < maxSpeed else maxSpeed
        
        # Acceleration Step
        mass = vehicleInfo["mass"] + vehicleState["totalOccupants"]*HUMAN_MASS
        k = mass/vehicleInfo["efficiencyAdjustedPower"]
        maxSpeedAdjustSquared = k*maxSpeed*maxSpeed
        initialSpeedAdjustSquared = k*initialSpeed*initialSpeed
        distanceToAccelerate = (maxSpeedAdjustSquared*maxSpeed-initialSpeedAdjustSquared*initialSpeed)/3
        timeToAccelerate = (maxSpeedAdjustSquared-initialSpeedAdjustSquared)/2

        if distanceToAccelerate > travelDistance and initialSpeed < speedAtSignal:
            # Can only accelerate
            speedAtSignal = math.cbrt(3*travelDistance/k+initialSpeed*initialSpeed*initialSpeed)
            timeToSignal = (k*speedAtSignal*speedAtSignal-initialSpeedAdjustSquared)/2
            return timeToSignal

        # Braking Step
        # NOTE: Uses regenerative braking with the generated watts equalling the efficiency Adjusted Power
        speedAtSignalAdjustSquared = k*speedAtSignal*speedAtSignal
        brakingDistance = (maxSpeedAdjustSquared*maxSpeed-speedAtSignalAdjustSquared*speedAtSignal)/3
        brakingTime = (maxSpeedAdjustSquared-speedAtSignalAdjustSquared)/2

        maxSpeedDistance = travelDistance - distanceToAccelerate - brakingDistance
        if maxSpeedDistance < 0:
            # Can only partially accelerate before braking
            maxSpeed = math.cbrt(((3*travelDistance/k)+initialSpeed*initialSpeed*initialSpeed+speedAtSignal*speedAtSignal*speedAtSignal)/2)
            timeToSignal = k*(maxSpeed*maxSpeed-(initialSpeed*initialSpeed+speedAtSignal*speedAtSignal)/2)
        else:
            # Max Speed Step
            maxSpeedTime = maxSpeedDistance / maxSpeed
            timeToSignal = maxSpeedTime + timeToAccelerate + brakingTime
        return timeToSignal

    def addNextVehicleEvent(self, vehicleId: int, departingPlatform: bool = False, streetSignalContinue: bool = False):
        vehicleState = self.vehicleStates[vehicleId]
        nextBlockInfo = self.getNextBlockOnLine(vehicleState["line"], vehicleState["routeIndex"], vehicleState["targetStop"], vehicleState["blockId"])
        if nextBlockInfo[0] == None:
            # This only happens if the network file has an error of some kind
            timeToSignal = 0#self.getTimeToSignal(vehicleId, False)
            self.addEvent(timeToSignal, "arriveAtEOL", [vehicleId])
            vehicleState["nextEvent"] = "arriveAtEOL"
            return 3
        
        nextBlock = nextBlockInfo[2]["blockId"]
        if not departingPlatform and self.blockInfo[nextBlockInfo[2]["blockId"]]["type"] == "platform":
            # Stop at station
            timeToSignal = self.getTimeToSignal(vehicleId, True, nextBlockInfo)
            self.addEvent(timeToSignal, "arriveAtPlatform", [vehicleId])
            vehicleState["nextEvent"] = "arriveAtPlatform"
            return 2

        self.blockStates[nextBlock]["queue"].append(vehicleId)
        if self.blockStates[nextBlock]["vehicle"] != None or len(self.blockStates[nextBlock]["queue"]) > 1:
            # Stop at signal
            timeToSignal = self.getTimeToSignal(vehicleId, True, nextBlockInfo)
            self.addEvent(timeToSignal, "stopAtSignal", [vehicleId])
            vehicleState["nextEvent"] = "stopAtSignal"
            return 1

        # Proceed to next block normally
        timeToSignal = self.getTimeToSignal(vehicleId, False, nextBlockInfo)
        self.addEvent(timeToSignal, "moveToNextBlock", [vehicleId])
        vehicleState["nextEvent"] = "moveToNextBlock"
        return 0

    # Converts time in iso8601 format to number of seconds since T000000
    @staticmethod
    def isoTimeToSeconds(isoTime: str):
        try:
            timeStart = isoTime.index("T")
        except ValueError:
            print(f"ERROR: Malformed iso time: \"{isoTime}\"")
            return -1

        hours = int(isoTime[timeStart+1:timeStart+3])
        minutes = int(isoTime[timeStart+3:timeStart+5])
        seconds = int(isoTime[timeStart+5:timeStart+7])
        
        return 3600*hours + 60*minutes + seconds

    def saveSimulatorState(self, saveFileName):
        savestate = {"lineStates": self.lineStates, "stationStates": {}}
        for line in self.lineStates:
            if(self.lineStates[line]["totalPassengerCount"] != 0):
                savestate["lineStates"][line]["averageTime"] = self.lineStates[line]["totalPassengerTime"]/self.lineStates[line]["totalPassengerCount"]
            else:
                savestate["lineStates"][line]["averageTime"] = 0
        for stationName in self.stationStates:
            savestate["stationStates"][stationName] = {"passengersServed": self.stationStates[stationName]["passengersServed"], "totalWaitingTime": self.stationStates[stationName]["totalWaitingTime"], "transferCount": self.stationStates[stationName]["transferCount"], "averageWaitingTime": self.stationStates[stationName]["totalWaitingTime"]/self.stationStates[stationName]["passengersServed"]}
        try:
            with open(saveFileName, 'w') as saveFile:
                json.dump(savestate, saveFile, indent=4)
                print("state saved succesfully!")
        except error:
          print(f"failed to save state with error: {error}")
