use anyhow::{Result, anyhow};
use std::ffi::CString;
use std::marker::PhantomData;
use std::ptr;
use simplesimconnect_sys::*;

pub use simplesimconnect_sys::DWORD;

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct InitPosition {
    pub latitude: f64,
    pub longitude: f64,
    pub altitude: f64,
    pub pitch: f64,
    pub bank: f64,
    pub heading: f64,
    pub on_ground: i32,
    pub airspeed: i32,
}

/// A safe wrapper around a SimConnect connection.
pub struct SimConnect {
    handle: HANDLE,
}

impl SimConnect {
    /// Opens a new connection to SimConnect.
    pub fn open(app_name: &str) -> Result<Self> {
        let mut handle: HANDLE = ptr::null_mut();
        let app_name_c = CString::new(app_name)?;

        unsafe {
            let hr = SimConnect_Open(
                &mut handle,
                app_name_c.as_ptr(),
                ptr::null_mut(),
                0,
                ptr::null_mut(),
                0,
            );

            if hr != 0 {
                // SimConnect_Open allocates the underlying client before it tries
                // to connect, and on failure (e.g. the sim isn't running) it
                // returns an error without freeing it, leaving the handle set.
                // Since we never build a SimConnect here, Drop won't run, so close
                // it ourselves — otherwise every reconnect attempt leaks a client.
                if !handle.is_null() {
                    SimConnect_Close(handle);
                }
                return Err(anyhow!("Failed to connect to SimConnect (HRESULT: {})", hr));
            }
        }

        Ok(SimConnect { handle })
    }

    /// Registers a data definition for a specific type.
    pub fn add_to_data_definition<T: Sized>(
        &self,
        define_id: DWORD,
        datum_name: &str,
        units_name: &str,
    ) -> Result<()> {
        let datum_name_c = CString::new(datum_name)?;
        let units_name_c = CString::new(units_name)?;

        unsafe {
            SimConnect_AddToDataDefinition(
                self.handle,
                define_id,
                datum_name_c.as_ptr(),
                units_name_c.as_ptr(),
                SIMCONNECT_DATATYPE_SIMCONNECT_DATATYPE_FLOAT64,
                0.0,
                SIMCONNECT_UNUSED,
            );
        }
        Ok(())
    }

    /// Adds a FLOAT64 datum with an explicit datum id and epsilon, for requests made with
    /// [`DATA_REQUEST_FLAG_TAGGED`] and [`DATA_REQUEST_FLAG_CHANGED`]: tagged data names each
    /// value by `datum_id`, and the sim only reports a value once it moves by more than
    /// `epsilon` from the last one it sent.
    pub fn add_tagged_f64_to_data_definition(
        &self,
        define_id: DWORD,
        datum_name: &str,
        units_name: &str,
        epsilon: f32,
        datum_id: DWORD,
    ) -> Result<()> {
        let datum_name_c = CString::new(datum_name)?;
        let units_name_c = CString::new(units_name)?;
        unsafe {
            let hr = SimConnect_AddToDataDefinition(
                self.handle,
                define_id,
                datum_name_c.as_ptr(),
                units_name_c.as_ptr(),
                SIMCONNECT_DATATYPE_SIMCONNECT_DATATYPE_FLOAT64,
                epsilon,
                datum_id,
            );
            if hr != 0 {
                return Err(anyhow!("Failed to add `{}` to a data definition (HRESULT: {})", datum_name, hr));
            }
        }
        Ok(())
    }

    pub fn add_string256_to_data_definition<T: Sized>(
        &self,
        define_id: DWORD,
        datum_name: &str,
    ) -> Result<()> {
        let datum_name_c = CString::new(datum_name)?;

        unsafe {
            SimConnect_AddToDataDefinition(
                self.handle,
                define_id,
                datum_name_c.as_ptr(),
                ptr::null(),
                SIMCONNECT_DATATYPE_SIMCONNECT_DATATYPE_STRING256,
                0.0,
                SIMCONNECT_UNUSED,
            );
        }
        Ok(())
    }


    /// Maps a client event id onto a named sim event (a "K event" such as
    /// `PAUSE_SET` or `AP_ALT_VAR_SET_ENGLISH`), so it can be transmitted.
    ///
    /// This and `transmit_client_event` are the only write paths in this
    /// wrapper; everything else here reads from the sim or manages AI objects.
    pub fn map_client_event_to_sim_event(
        &self,
        event_id: DWORD,
        event_name: &str,
    ) -> Result<()> {
        let event_name_c = CString::new(event_name)?;
        unsafe {
            let hr = SimConnect_MapClientEventToSimEvent(
                self.handle,
                event_id,
                event_name_c.as_ptr(),
            );
            if hr != 0 {
                return Err(anyhow!(
                    "Failed to map client event `{}` (HRESULT: {})",
                    event_name,
                    hr
                ));
            }
        }
        Ok(())
    }

    /// Sends a previously mapped client event to the user's aircraft.
    ///
    /// Note that a successful return only means the sim accepted the event, not
    /// that anything happened: add-on aircraft frequently implement their own
    /// autopilot against internal variables and ignore the stock events.
    pub fn transmit_client_event(&self, event_id: DWORD, data: DWORD) -> Result<()> {
        unsafe {
            let hr = SimConnect_TransmitClientEvent(
                self.handle,
                SIMCONNECT_OBJECT_ID_USER,
                event_id,
                data,
                SIMCONNECT_GROUP_PRIORITY_HIGHEST,
                SIMCONNECT_EVENT_FLAG_GROUPID_IS_PRIORITY,
            );
            if hr != 0 {
                return Err(anyhow!("Failed to transmit client event (HRESULT: {})", hr));
            }
        }
        Ok(())
    }

    /// Subscribes to a system event.
    pub fn subscribe_to_system_event(&self, event_id: DWORD, system_event_name: &str) -> Result<()> {
        let system_event_name_c = CString::new(system_event_name)?;
        unsafe {
            let hr = SimConnect_SubscribeToSystemEvent(self.handle, event_id, system_event_name_c.as_ptr());
            if hr != 0 {
                return Err(anyhow!("Failed to subscribe to system event (HRESULT: {})", hr));
            }
        }
        Ok(())
    }

    /// Requests data for a specific sim object at a regular interval.
    pub fn request_data_on_sim_object(
        &self,
        request_id: DWORD,
        define_id: DWORD,
        object_id: DWORD,
        period: SIMCONNECT_PERIOD,
    ) -> Result<()> {
        unsafe {
            let hr = SimConnect_RequestDataOnSimObject(
                self.handle,
                request_id,
                define_id,
                object_id,
                period,
                0,
                0,
                0,
                0,
            );

            if hr != 0 {
                return Err(anyhow!("Failed to request data (HRESULT: {})", hr));
            }
        }
        Ok(())
    }

    /// Like [`Self::request_data_on_sim_object`], with request flags such as
    /// [`DATA_REQUEST_FLAG_CHANGED`] | [`DATA_REQUEST_FLAG_TAGGED`].
    pub fn request_data_on_sim_object_with_flags(
        &self,
        request_id: DWORD,
        define_id: DWORD,
        object_id: DWORD,
        period: SIMCONNECT_PERIOD,
        flags: DWORD,
    ) -> Result<()> {
        unsafe {
            let hr = SimConnect_RequestDataOnSimObject(
                self.handle,
                request_id,
                define_id,
                object_id,
                period,
                flags,
                0,
                0,
                0,
            );
            if hr != 0 {
                return Err(anyhow!("Failed to request data (HRESULT: {})", hr));
            }
        }
        Ok(())
    }

    pub fn ai_create_non_atc_aircraft(
        &self,
        container_title: &str,
        tail_number: &str,
        init_pos: InitPosition,
        request_id: DWORD,
    ) -> Result<()> {
        let container_title_c = CString::new(container_title)?;
        let tail_number_c = CString::new(tail_number)?;

        unsafe {
            let hr = SimConnect_AICreateNonATCAircraft(
                self.handle,
                container_title_c.as_ptr(),
                tail_number_c.as_ptr(),
                std::mem::transmute(init_pos),
                request_id,
            );

            if hr != 0 {
                return Err(anyhow!("Failed to create AI aircraft (HRESULT: {})", hr));
            }
        }
        Ok(())
    }

    /// Creates a non-ATC AI aircraft with an explicit livery (the `_EX1` variant).
    /// Pass an empty string for `livery` to use the model's default livery.
    pub fn ai_create_non_atc_aircraft_ex1(
        &self,
        container_title: &str,
        livery: &str,
        tail_number: &str,
        init_pos: InitPosition,
        request_id: DWORD,
    ) -> Result<()> {
        let container_title_c = CString::new(container_title)?;
        let livery_c = CString::new(livery)?;
        let tail_number_c = CString::new(tail_number)?;

        unsafe {
            let hr = SimConnect_AICreateNonATCAircraft_EX1(
                self.handle,
                container_title_c.as_ptr(),
                livery_c.as_ptr(),
                tail_number_c.as_ptr(),
                std::mem::transmute(init_pos),
                request_id,
            );

            if hr != 0 {
                return Err(anyhow!("Failed to create AI aircraft EX1 (HRESULT: {})", hr));
            }
        }
        Ok(())
    }

    pub fn ai_release_control(
        &self,
        object_id: DWORD,
        request_id: DWORD,
    ) -> Result<()> {
        unsafe {
            let hr = SimConnect_AIReleaseControl(
                self.handle,
                object_id,
                request_id,
            );

            if hr != 0 {
                return Err(anyhow!("Failed to release AI control (HRESULT: {})", hr));
            }
        }
        Ok(())
    }


    pub fn ai_remove_object(
        &self,
        object_id: DWORD,
        request_id: DWORD,
    ) -> Result<()> {
        unsafe {
            let hr = SimConnect_AIRemoveObject(
                self.handle,
                object_id,
                request_id,
            );
            if hr != 0 {
                return Err(anyhow!("Failed to remove AI object (HRESULT: {})", hr));
            }
        }
        Ok(())
    }


    pub fn enumerate_sim_objects_and_liveries(
        &self,
        request_id: DWORD,
        simobject_type: SIMCONNECT_SIMOBJECT_TYPE,
    ) -> Result<()> {
        unsafe {
            let hr = SimConnect_EnumerateSimObjectsAndLiveries(
                self.handle,
                request_id,
                simobject_type,
            );
            if hr != 0 {
                return Err(anyhow!("Failed to enumerate simobjects and liveries (HRESULT: {})", hr));
            }
        }
        Ok(())
    }

    /// Adds a field, or an `OPEN <object>` / `CLOSE <object>` around child objects, to a
    /// facility definition, such as `OPEN AIRPORT`, `OPEN RUNWAY`, `LATITUDE`.
    pub fn add_to_facility_definition(&self, define_id: DWORD, field: &str) -> Result<()> {
        let field_c = CString::new(field)?;
        unsafe {
            let hr = SimConnect_AddToFacilityDefinition(self.handle, define_id, field_c.as_ptr());
            if hr != 0 {
                return Err(anyhow!("Failed to add `{}` to a facility definition (HRESULT: {})", field, hr));
            }
        }
        Ok(())
    }

    /// Requests a facility's data by its definition: one [`FacilityData`] message per
    /// object, then a [`DispatchMessage::as_facility_data_end`].
    pub fn request_facility_data(&self, define_id: DWORD, request_id: DWORD, icao: &str, region: &str) -> Result<()> {
        let icao_c = CString::new(icao)?;
        let region_c = CString::new(region)?;
        unsafe {
            let hr = SimConnect_RequestFacilityData(self.handle, define_id, request_id, icao_c.as_ptr(), region_c.as_ptr());
            if hr != 0 {
                return Err(anyhow!("Failed to request facility data for {} (HRESULT: {})", icao, hr));
            }
        }
        Ok(())
    }

    /// Requests the airports the sim has loaded around the aircraft, answered in one or more
    /// [`DispatchMessage::as_airport_list`] messages.
    pub fn request_airport_list(&self, request_id: DWORD) -> Result<()> {
        unsafe {
            let hr = SimConnect_RequestFacilitiesList_EX1(
                self.handle,
                SIMCONNECT_FACILITY_LIST_TYPE_SIMCONNECT_FACILITY_LIST_TYPE_AIRPORT,
                request_id,
            );
            if hr != 0 {
                return Err(anyhow!("Failed to request the airport list (HRESULT: {})", hr));
            }
        }
        Ok(())
    }

    /// Polls for the next message from SimConnect.
    pub fn get_next_dispatch(&self) -> Result<Option<DispatchMessage<'_>>> {
        let mut p_data: *mut SIMCONNECT_RECV = ptr::null_mut();
        let mut cb_data: DWORD = 0;

        unsafe {
            let hr = SimConnect_GetNextDispatch(self.handle, &mut p_data, &mut cb_data);

            if hr != 0 {
                return Ok(None);
            }

            if p_data.is_null() {
                return Ok(None);
            }

            let recv_id = (*p_data).dwID;
            Ok(Some(DispatchMessage {
                data: p_data,
                size: cb_data,
                recv_id,
                _phantom: PhantomData,
            }))
        }
    }
}

impl Drop for SimConnect {
    fn drop(&mut self) {
        unsafe {
            SimConnect_Close(self.handle);
        }
    }
}

/// A message received from SimConnect.
pub struct DispatchMessage<'a> {
    data: *mut SIMCONNECT_RECV,
    /// Bytes at `data`, as SimConnect reported them.
    size: DWORD,
    recv_id: DWORD,
    _phantom: PhantomData<&'a ()>,
}

#[derive(Debug, Clone, Copy)]
pub struct SimConnectEvent {
    pub event_id: DWORD,
    pub data: DWORD,
}

#[derive(Debug, Clone, Copy)]
pub struct SimConnectException {
      pub exception: DWORD,
      pub send_id: DWORD,
      pub index:DWORD,
}

/// Constants for message IDs.
pub const RECV_ID_SIMOBJECT_DATA: DWORD = SIMCONNECT_RECV_ID_SIMCONNECT_RECV_ID_SIMOBJECT_DATA as DWORD;
pub const RECV_ID_QUIT: DWORD = SIMCONNECT_RECV_ID_SIMCONNECT_RECV_ID_QUIT as DWORD;
pub const RECV_ID_EXCEPTION: DWORD = SIMCONNECT_RECV_ID_SIMCONNECT_RECV_ID_EXCEPTION as DWORD;
pub const RECV_ID_OPEN: DWORD = SIMCONNECT_RECV_ID_SIMCONNECT_RECV_ID_OPEN as DWORD;
pub const RECV_ID_EVENT: DWORD = SIMCONNECT_RECV_ID_SIMCONNECT_RECV_ID_EVENT as DWORD;
pub const RECV_ID_EVENT_FILENAME: DWORD = SIMCONNECT_RECV_ID_SIMCONNECT_RECV_ID_EVENT_FILENAME as DWORD;
pub const RECV_ID_ASSIGNED_OBJECT_ID: DWORD = SIMCONNECT_RECV_ID_SIMCONNECT_RECV_ID_ASSIGNED_OBJECT_ID as DWORD;
pub const RECV_ID_ENUMERATE_SIMOBJECT_AND_LIVERY_LIST: DWORD = SIMCONNECT_RECV_ID_SIMCONNECT_RECV_ID_ENUMERATE_SIMOBJECT_AND_LIVERY_LIST as DWORD;
pub const RECV_ID_AIRPORT_LIST: DWORD = SIMCONNECT_RECV_ID_SIMCONNECT_RECV_ID_AIRPORT_LIST as DWORD;
pub const RECV_ID_FACILITY_DATA: DWORD = SIMCONNECT_RECV_ID_SIMCONNECT_RECV_ID_FACILITY_DATA as DWORD;
pub const RECV_ID_FACILITY_DATA_END: DWORD = SIMCONNECT_RECV_ID_SIMCONNECT_RECV_ID_FACILITY_DATA_END as DWORD;

/// Facility object types, in [`FacilityData::kind`].
pub const FACILITY_DATA_AIRPORT: DWORD = SIMCONNECT_FACILITY_DATA_TYPE_SIMCONNECT_FACILITY_DATA_AIRPORT as DWORD;
pub const FACILITY_DATA_RUNWAY: DWORD = SIMCONNECT_FACILITY_DATA_TYPE_SIMCONNECT_FACILITY_DATA_RUNWAY as DWORD;
pub const FACILITY_DATA_PAVEMENT: DWORD = SIMCONNECT_FACILITY_DATA_TYPE_SIMCONNECT_FACILITY_DATA_PAVEMENT as DWORD;

/// An airport in an airport list.
#[derive(Debug, Clone)]
pub struct ListedAirport {
    pub ident: String,
    pub region: String,
    pub latitude: f64,
    pub longitude: f64,
    pub altitude: f64,
}

/// One message of an airport list: `entry` of `out_of`.
#[derive(Debug, Clone)]
pub struct AirportList {
    pub request_id: DWORD,
    pub entry: DWORD,
    pub out_of: DWORD,
    pub airports: Vec<ListedAirport>,
}

/// One object of a facility data request: its fields packed in the definition's order.
#[derive(Debug)]
pub struct FacilityData<'a> {
    pub request_id: DWORD,
    pub unique_id: DWORD,
    pub parent_id: DWORD,
    /// [`FACILITY_DATA_AIRPORT`], [`FACILITY_DATA_RUNWAY`], [`FACILITY_DATA_PAVEMENT`]...
    pub kind: DWORD,
    pub data: &'a [u8],
}

fn c_string(chars: &[std::os::raw::c_char]) -> String {
    let bytes: Vec<u8> = chars.iter().take_while(|c| **c != 0).map(|c| *c as u8).collect();
    String::from_utf8_lossy(&bytes).into_owned()
}

/// The sim's identity, from the message SimConnect sends first on every connection.
#[derive(Debug, Clone)]
pub struct SimInfo {
    pub application_name: String,
    /// The application's version: major, minor, build major, build minor.
    pub version: [DWORD; 4],
}

#[derive(Debug, Clone, Copy)]
pub struct AssignedObjectId {
    pub request_id: DWORD,
    pub object_id: DWORD,
}

impl<'a> DispatchMessage<'a> {
    /// Returns the ID of the received message.
    pub fn id(&self) -> DWORD {
        self.recv_id
    }

    /// Checks if the message is a Quit message.
    pub fn is_quit(&self) -> bool {
        self.recv_id == RECV_ID_QUIT
    }

    /// Attempts to parse the message as sim object data.
    pub fn as_sim_object_data<T: Sized>(&self) -> Option<&T> {
        if self.recv_id == RECV_ID_SIMOBJECT_DATA {
            unsafe {
                let p_obj_data = self.data as *mut SIMCONNECT_RECV_SIMOBJECT_DATA;
                let p_actual_data = ptr::addr_of!((*p_obj_data).dwData) as *const T;
                Some(&*p_actual_data)
            }
        } else {
            None
        }
    }

    /// Parses sim object data requested with [`DATA_REQUEST_FLAG_TAGGED`] over a definition
    /// of FLOAT64 datums only: `(datum_id, value)` for each datum the message carries. With
    /// [`DATA_REQUEST_FLAG_CHANGED`], only the datums that changed.
    pub fn as_tagged_f64(&self) -> Option<Vec<(DWORD, f64)>> {
        if self.recv_id != RECV_ID_SIMOBJECT_DATA {
            return None;
        }
        // SimConnect packs each datum as a DWORD id followed by its value, unaligned.
        const PAIR: usize = std::mem::size_of::<DWORD>() + std::mem::size_of::<f64>();
        unsafe {
            let p_obj_data = self.data as *const SIMCONNECT_RECV_SIMOBJECT_DATA;
            let count = (*p_obj_data).dwDefineCount as usize;
            let start = ptr::addr_of!((*p_obj_data).dwData) as *const u8;
            let offset = start.offset_from(self.data as *const u8) as usize;
            let available = (self.size as usize).saturating_sub(offset) / PAIR;
            Some(
                (0..count.min(available))
                    .map(|i| {
                        let pair = start.add(i * PAIR);
                        let id = ptr::read_unaligned(pair as *const DWORD);
                        let value = ptr::read_unaligned(pair.add(4) as *const f64);
                        (id, value)
                    })
                    .collect(),
            )
        }
    }

    /// Attempts to parse the message as an event.
    pub fn as_event(&self) -> Option<SimConnectEvent> {
        if self.recv_id == RECV_ID_EVENT {
            unsafe {
                let p_event = self.data as *mut SIMCONNECT_RECV_EVENT;
                Some(SimConnectEvent {
                    event_id: (*p_event).uEventID,
                    data: (*p_event).dwData,
                })
            }
        } else {
            None
        }
    }

    /// Parses a system event that names a file, such as `FlightLoaded` or `AircraftLoaded`:
    /// the event id and the file's path.
    pub fn as_event_filename(&self) -> Option<(DWORD, String)> {
        if self.recv_id != RECV_ID_EVENT_FILENAME {
            return None;
        }
        unsafe {
            let event = &*(self.data as *const SIMCONNECT_RECV_EVENT_FILENAME);
            let name = &*(&event.szFileName as *const [std::os::raw::c_char; 260] as *const [u8; 260]);
            let end = name.iter().position(|b| *b == 0).unwrap_or(name.len());
            Some((event._base.uEventID, String::from_utf8_lossy(&name[..end]).into_owned()))
        }
    }

    /// Attempts to parse the message as an exception.
    pub fn as_exception(&self) -> Option<SimConnectException> {
        if self.recv_id == RECV_ID_EXCEPTION {
            unsafe {
                let p_exception = self.data as *mut SIMCONNECT_RECV_EXCEPTION;
                Some(SimConnectException {
                    exception: (*p_exception).dwException,
                    send_id: (*p_exception).dwSendID,
                    index: (*p_exception).dwIndex,
                })
            }
        } else {
            None
        }
    }

    /// Parses the connection's opening message.
    pub fn as_open(&self) -> Option<SimInfo> {
        if self.recv_id != RECV_ID_OPEN {
            return None;
        }
        unsafe {
            let open = &*(self.data as *const SIMCONNECT_RECV_OPEN);
            let name = &*(&open.szApplicationName as *const [std::os::raw::c_char; 256] as *const [u8; 256]);
            let end = name.iter().position(|b| *b == 0).unwrap_or(name.len());
            Some(SimInfo {
                application_name: String::from_utf8_lossy(&name[..end]).into_owned(),
                version: [
                    open.dwApplicationVersionMajor,
                    open.dwApplicationVersionMinor,
                    open.dwApplicationBuildMajor,
                    open.dwApplicationBuildMinor,
                ],
            })
        }
    }

    pub fn as_assigned_object_id(&self) -> Option<AssignedObjectId> {
        if self.recv_id == RECV_ID_ASSIGNED_OBJECT_ID {
            unsafe {
                let p_data = self.data as *mut SIMCONNECT_RECV_ASSIGNED_OBJECT_ID;
                Some(AssignedObjectId {
                    request_id: (*p_data).dwRequestID,
                    object_id: (*p_data).dwObjectID,
                })
            }
        } else {
            None
        }
    }

    /// Returns the request ID if the message is sim object data.
    pub fn request_id(&self) -> Option<DWORD> {
        if self.recv_id == RECV_ID_SIMOBJECT_DATA {
            unsafe {
                let p_obj_data = self.data as *mut SIMCONNECT_RECV_SIMOBJECT_DATA;
                Some((*p_obj_data).dwRequestID)
            }
        } else {
            None
        }
    }

    /// Parses one message of an airport list.
    pub fn as_airport_list(&self) -> Option<AirportList> {
        if self.recv_id != RECV_ID_AIRPORT_LIST {
            return None;
        }
        unsafe {
            let list = self.data as *const SIMCONNECT_RECV_AIRPORT_LIST;
            let head = &(*list)._base;
            let start = ptr::addr_of!((*list).rgData) as *const u8;
            let offset = start.offset_from(self.data as *const u8) as usize;
            let entry = std::mem::size_of::<SIMCONNECT_DATA_FACILITY_AIRPORT>();
            let count = (head.dwArraySize as usize).min((self.size as usize).saturating_sub(offset) / entry);
            let airports = (0..count)
                .map(|i| {
                    let a = ptr::read_unaligned(start.add(i * entry) as *const SIMCONNECT_DATA_FACILITY_AIRPORT);
                    ListedAirport {
                        ident: c_string(&a.Ident),
                        region: c_string(&a.Region),
                        latitude: a.Latitude,
                        longitude: a.Longitude,
                        altitude: a.Altitude,
                    }
                })
                .collect();
            Some(AirportList { request_id: head.dwRequestID, entry: head.dwEntryNumber, out_of: head.dwOutOf, airports })
        }
    }

    /// Parses one object of a facility data request.
    pub fn as_facility_data(&self) -> Option<FacilityData<'_>> {
        if self.recv_id != RECV_ID_FACILITY_DATA {
            return None;
        }
        unsafe {
            let fd = self.data as *const SIMCONNECT_RECV_FACILITY_DATA;
            let start = ptr::addr_of!((*fd).Data) as *const u8;
            let offset = start.offset_from(self.data as *const u8) as usize;
            let len = (self.size as usize).saturating_sub(offset);
            Some(FacilityData {
                request_id: ptr::read_unaligned(ptr::addr_of!((*fd).UserRequestId)),
                unique_id: ptr::read_unaligned(ptr::addr_of!((*fd).UniqueRequestId)),
                parent_id: ptr::read_unaligned(ptr::addr_of!((*fd).ParentUniqueRequestId)),
                kind: ptr::read_unaligned(ptr::addr_of!((*fd).Type)),
                data: std::slice::from_raw_parts(start, len),
            })
        }
    }

    /// The request id of a finished facility data request.
    pub fn as_facility_data_end(&self) -> Option<DWORD> {
        if self.recv_id != RECV_ID_FACILITY_DATA_END {
            return None;
        }
        unsafe {
            let end = self.data as *const SIMCONNECT_RECV_FACILITY_DATA_END;
            Some(ptr::read_unaligned(ptr::addr_of!((*end).RequestId)))
        }
    }

    pub fn as_enumerate_simobject_and_livery_list(&self) -> Option<&SIMCONNECT_RECV_ENUMERATE_SIMOBJECT_AND_LIVERY_LIST> {
        if self.recv_id == RECV_ID_ENUMERATE_SIMOBJECT_AND_LIVERY_LIST {
            unsafe {
                Some(&*(self.data as *const SIMCONNECT_RECV_ENUMERATE_SIMOBJECT_AND_LIVERY_LIST))
            }
        } else {
            None
        }
    }
}

/// Constants for common SimObject IDs.
pub const OBJECT_ID_USER: DWORD = SIMCONNECT_OBJECT_ID_USER;

/// Constants for common periods.
pub const PERIOD_SECOND: SIMCONNECT_PERIOD = SIMCONNECT_PERIOD_SIMCONNECT_PERIOD_SECOND;
pub const PERIOD_NEVER: SIMCONNECT_PERIOD = SIMCONNECT_PERIOD_SIMCONNECT_PERIOD_NEVER;
pub const PERIOD_SIM_FRAME: SIMCONNECT_PERIOD = SIMCONNECT_PERIOD_SIMCONNECT_PERIOD_SIM_FRAME;
pub const PERIOD_VISUAL_FRAME: SIMCONNECT_PERIOD = SIMCONNECT_PERIOD_SIMCONNECT_PERIOD_VISUAL_FRAME;

/// Request flags for [`SimConnect::request_data_on_sim_object_with_flags`].
pub const DATA_REQUEST_FLAG_CHANGED: DWORD = SIMCONNECT_DATA_REQUEST_FLAG_CHANGED;
pub const DATA_REQUEST_FLAG_TAGGED: DWORD = SIMCONNECT_DATA_REQUEST_FLAG_TAGGED;
