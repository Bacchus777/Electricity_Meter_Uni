// ############################################################################//
//                                                                             //
//    ... перезагрузить z2m, что бы конвертер применился                       //
//                                                                             //
//#############################################################################//

const {
    electricityMeter,
    numeric,
    temperature,
    enumLookup,
} = require('zigbee-herdsman-converters/lib/modernExtend');

const defaultReporting = {min: 0, max: 3600, change: 0};

function energy(args){
    const {name, cluster, attribute, zigbeeCommandOptions, reporting, scale, precision, endpointNames} = args;
    const attributeKey = isString(attribute) ? attribute : attribute.ID;
    const access = ea[args.access ?? "ALL"];
    const mExtend = m.numeric(args);

    const fromZigbee = [
        {
            cluster: "seMetering",
            type: ["attributeReport", "readResponse"],
            convert: (model, msg, publish, options, meta) => {
                if (attributeKey in msg.data) {
                    let value = (msg.data[attributeKey] as number) & 0xffffffff;
                    assertNumber(value);

                    if (scale !== undefined) {
                        value = typeof scale === "number" ? value / scale : scale(value, "from");
                    }
                    assertNumber(value);
                    if (precision != null) value = precisionRound(value, precision);

                    return {[name]: value};
                }
            },
        } 
    ];

    const toZigbee = [
        {
            key: [name],
            convertSet:
                access & ea.SET
                    ? async (entity, key, value, meta) => {
                          assertNumber(value, key);
                          let payloadValue = value;
                          if (scale !== undefined) {
                              payloadValue = typeof scale === "number" ? payloadValue * scale : scale(payloadValue, "to");
                          }
                          assertNumber(payloadValue);
                          if (precision != null) payloadValue = precisionRound(payloadValue, precision);
                          const payload: TPartialClusterAttributes<"genTime"> | RawClusterAttributes = isString(attribute)
                              ? {[attribute]: payloadValue}
                              : {[attribute.ID]: {value: payloadValue, type: attribute.type}};
                          await determineEndpoint(entity, meta, cluster).write(cluster, payload, zigbeeCommandOptions);
                          return {state: {[key]: value}};
                      }
                    : undefined,
            convertGet:
                access & ea.GET
                    ? async (entity, key, meta) => {
                          await determineEndpoint(entity, meta, cluster).read(cluster, [attributeKey], zigbeeCommandOptions);
                      }
                    : undefined,
        },
    ];

    const configure;
    configure.push(m.setupConfigureForBinding(cluster, "input"));
    if (reporting) {
        configure.push(m.setupConfigureForReporting(cluster, attribute, {config: reporting, access, endpointNames}));
    }

    return {...mExtend, fromZigbee, toZigbee, configure, isModernExtend: true};
}

const definition = {
        zigbeeModel: ["Universal_Meter"],
        model: "Universal_Meter",
        description: "Zigbee universal electricity meter",
        vendor: "Bacchus",
        extend: [
            electricityMeter({
                cluster: "electrical",
                electricalMeasurementType: "ac",
                voltage: electicityReporting,
                current: electicityReporting,
                power: electicityReporting,
                threePhase: true,
            }),
            energy({
                name: "energy_t1",
                unit: "kWh",
                cluster: "seMetering",
                attribute: "currentTier1SummDelivered",
                description: "Energy on tariff 1",
                access: "STATE_GET",
                scale: 1000,
                precision: 3,
                reporting: electicityReporting,
            }),
            energy({
                name: "energy_t2",
                unit: "kWh",
                cluster: "seMetering",
                attribute: "currentTier2SummDelivered",
                description: "Energy on tariff 2",
                access: "STATE_GET",
                scale: 1000,
                precision: 3,
                reporting: electicityReporting,
            }),
            energy({
                name: "energy_t3",
                unit: "kWh",
                cluster: "seMetering",
                attribute: "currentTier3SummDelivered",
                description: "Energy on tariff 3",
                access: "STATE_GET",
                scale: 1000,
                precision: 3,
                reporting: electicityReporting,
            }),
            energy({
                name: "energy_t4",
                unit: "kWh",
                cluster: "seMetering",
                attribute: "currentTier4SummDelivered",
                description: "Energy on tariff 4",
                access: "STATE_GET",
                scale: 1000,
                precision: 3,
                reporting: electicityReporting,
            }),
            energy({
                name: "energy_all",
                unit: "kWh",
                cluster: "seMetering",
                attribute: "currentSummDelivered",
                description: "Energy on all tariffs",
                access: "STATE_GET",
                scale: 1000,
                precision: 3,
                reporting: electicityReporting,
            }),
            numeric({
                name: "measurement_period",
                unit: "sec",
                valueMin: 10,
                valueMax: 600,
                cluster: "seMetering",
                attribute: {ID: 0xf002, type: 0x21},
                description: "Measurement Period",
                access: "ALL",
            }),
            numeric({
                name: "device_address",
                cluster: "seMetering",
                attribute: {ID: 0xf001, type: 0x23},
                description: "Device Address",
                access: "ALL",
                valueMin: 0,
                valueMax: 99999999,
            }),
            enumLookup({
                name: "Device TYpe",
                lookup: {"Mercury": 0, "Mercury 3 Phase": 1},
                cluster: "genPowerCfg",
                attribute: {ID: 0xF003, type: 0x30},
                description: "Selcet electricity meter type",
                access: "ALL",
            }),
            temperature({
                precision: 2,
                reporting: defaultReporting,
            }),
        ],
        configure: async (device, coordinatorEndpoint) => {
            await device.getEndpoint(2).read("seMetering", [0xf001, 0xf002, 0xf003]);
        },
    },
;

module.exports = definition;