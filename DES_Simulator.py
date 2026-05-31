import numpy as np
import matplotlib.pyplot as plt

"""
    Class to manage a simulator for a discrete event system(DES).
    The class tracks the scheduled event list, simulator state, and simulator time necessary to simulate a DES,
    as well as the history of all states throughout the runtime of the simulator necessary to postprocess and/or display the simulation results.
    Implementations of a specific DES should extend off of this class and override the constructor and reset functions.
"""
class DES_Simulator:
    
    # Constructor for the Discrete Event System Simulator
    # @param: name: str - the name of the simulator, doesn't have an impact on the simulation execution
    # @overriding: This function should be overridden to set the initial state (in self.initState), and the names and functions associated with the events (in self.eventCallbacks) of the simulated DES.
    def __init__(self, name: str = "DES", isExternallyControlled = False):
        self.simTime = 0
        # The event schedule is stored as a list of 2-element tuples.
        # The 1st element of the tuple is the simulator time at which the event occurs
        # The 2nd element of the tuple is the event identifier string.
        self.eventSchedule = []
        self.eventCallbacks = {}
        self.eventCount = {}
        self.initState = []
        self.state = []
        self.name = name
        self.isExternallyControlled = isExternallyControlled
        
    # Resets the state of the simulator to time=0
    # @overriding: This function should be overridden to add the events of the simulated DES that are valid from the initial state to the event schedule.
    def reset(self):
        self.simTime = 0
        self.eventSchedule = []
        self.eventCount = {}
        for event in self.eventCallbacks:
            self.eventCount[event] = 0
        self.state = self.initState.copy()
        
    # Adds an event registered in the self.eventCallbacks dict to the event schedule.
    # @param: intereventTime: float - the time until the event occurs
    # @param: eventID: str - the event identifier string associated with the event function in self.eventCallbacks
    # @param: arguments: list - additional arguments to be passed into the event callback
    def addEvent(self, intereventTime: float, eventID: str, arguments: list = []):
        if(self.isExternallyControlled):
            return
        self.eventSchedule.append((self.simTime + intereventTime,eventID,arguments))

    # Adds an event registered in the self.eventCallbacks dict to the event schedule.
    # @param: eventTime: float - the time when the event occurs
    # @param: eventID: str - the event identifier string associated with the event function in self.eventCallbacks
    # @param: arguments: list - additional arguments to be passed into the event callback
    def addEventAtTime(self, eventTime: float, eventID: str, arguments: list = []):
        if(self.isExternallyControlled):
            return
        self.eventSchedule.append((eventTime, eventID, arguments))

    # Adds an event registered in the self.eventCallbacks dict to the event schedule.
    # @param: rate: float - the rate of the event in an exponential distribution; used to randomly generate the time until the event occurs.
    # @param: eventID: str - the event identifier string associated with the event function in self.eventCallbacks
    # @param: arguments: list - additional arguments to be passed into the event callback
    def addExponentialEvent(self, rate: float, eventID: str, arguments: list = []):
        if(self.isExternallyControlled):
            return
        intereventTime = self.generateExponentialTime(rate)
        self.eventSchedule.append((intereventTime, eventID, arguments))

    # Removes from the event schedule with the matching eventID and arguments
    # @param: eventID: str - the event identifier string associated with the event function in self.eventCallbacks
    # @param: arguments: list - additional arguments to be passed into the event callback
    # @returns: int - 1 if event found and removed, 0 otherwise
    def removeEventFromSchedule(self, eventID, arguments: list = []):
        for eventIndex in range(len(self.eventSchedule)):
            if eventID == self.eventSchedule[eventIndex][1]:
                isEvent = True
                for argIndex in range(len(arguments)):
                    if arguments[argIndex] != self.eventSchedule[eventIndex][2][argIndex]:
                        isEvent = False
                        break
                if isEvent:
                    self.eventSchedule.pop(eventIndex)
                    return 1
        return 0

    # Triggers one of the registered events and updates the time by deltaTime.
    # This is useful when this event is caused by an outside source, such as when this DES is component of a larger DES.
    # Removes any instance of this eventID from the schedule before calling.
    # @param: eventID: str - the event identifier string associated with the event function in self.eventCallbacks
    # @param: deltaTime: float - the amount of time that elapses before the event occurs
    # @param: arguments: list - additional arguments to be passed into the event callback
    def triggerEvent(self, eventID: str, deltaTime: float, arguments: list = []):
        # Remove eventID from eventSchedule if this DES isn't completely externally controlled
        if(not self.isExternallyControlled):
            self.eventSchedule[:] = [row for row in self.eventSchedule if row[1] != eventID]
        self.simTime += deltaTime
        
        if(eventID in self.eventCallbacks):
            self.eventCount[eventID] += 1
            self.eventCallbacks[eventID](deltaTime,*arguments)
        if(not self.isExternallyControlled):
            self.eventSchedule.sort()
        

    # Runs the simulator for a set duration from the present simulator time.
    # @param: duration: float - delta time to run the simulator for
    def runSim_duration(self, duration: float):
        targetTime = self.simTime + duration
        self.runSim_until(targetTime)

    # Runs the simulator until the simulator time has reached the input target.
    # @param: targetTime: float - the time at which the simulator will stop running
    def runSim_until(self, targetTime: float):
        if(targetTime < self.simTime): # targetTime is in the past
            return
        while(len(self.eventSchedule) > 0 and self.eventSchedule[0][0] < targetTime):
            self.runNextEvent()
        deltaTime = targetTime - self.simTime
        self.simTime = targetTime
    
    # Runs the simulator until a given event has occured a requested number of times.
    # @param: eventID: str - identifier string for the event being counted
    # @param: targetCount: int - the number of times the event needs to have occured before the simulator stops
    def runSim_eventCount(self, eventID: str, targetCount: int):
        while(len(self.eventSchedule) > 0 and self.eventCount[eventID] < targetCount):
            self.runNextEvent()
        
    # Runs the next event in the eventSchedule.
    def runNextEvent(self):
        (time, eventID, arguments) = self.eventSchedule.pop(0)
        deltaTime = time - self.simTime
        self.simTime = time
        self.eventCount[eventID] += 1
        self.eventCallbacks[eventID](deltaTime, *arguments)
        self.eventSchedule.sort()
    
    # Generates a random variate on an exponential distribution: F(x)=1-e^(-rate*x).
    # This can be used to represent a poisson process with the given rate.
    # @param: rate: float - the average rate of events on the exponential distribution
    # @returns: exponential random variate: float
    def generateExponentialTime(self, rate: float):
        u = np.random.rand()
        return -np.log(1-u)/rate
    
