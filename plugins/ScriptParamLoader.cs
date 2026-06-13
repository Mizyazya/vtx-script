using System;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using System.Collections.Generic;
using System.Reflection;
using System.Text;
using MissionPlanner.Plugin;
using MissionPlanner.Utilities;
using Newtonsoft.Json;
using Newtonsoft.Json.Linq;
using log4net;

namespace ScriptParamLoader
{
    /// <summary>
    /// Mission Planner plugin that injects parameter metadata from *.json files
    /// placed in the ScriptParams folder into MP's in-memory parameter repository.
    ///
    /// Folder locations (checked in order):
    ///   1. Next to plugin DLL/CS: plugins\ScriptParams\
    ///   2. MP data directory:     C:\ProgramData\Mission Planner\ScriptParams\
    ///
    /// The folder is created automatically on first run.
    /// Each JSON file is validated before use; invalid files are skipped with a log message.
    ///
    /// JSON format (vtxd.json example):
    /// {
    ///   "name": "VTXD Script",
    ///   "params": [
    ///     {
    ///       "name": "VTXD_Power_SW",        // required
    ///       "label": "Human-readable name",  // optional → humanName attribute
    ///       "doc":   "Description text",     // optional → documentation attribute
    ///       "range": "1 16",                 // optional → <field name="Range">
    ///       "units": "channel",              // optional → <field name="Units">
    ///       "increment": "1",                // optional → <field name="Increment">
    ///       "values": { "0": "Off", "1": "On" }  // optional → <values><value ...>
    ///     }
    ///   ]
    /// }
    /// </summary>
    public class ScriptParamLoader : Plugin
    {
        public override string Name    { get; } = "Script Param Loader";
        public override string Version { get; } = "2.0";
        public override string Author  { get; } = "Artem";

        private const string MARKER         = "ScriptParamLoader";
        private const string FOLDER_NAME    = "ScriptParams";

        private static readonly ILog _log = LogManager.GetLogger(typeof(ScriptParamLoader));

        private readonly List<XElement> _customParams = new List<XElement>();
        private string _scriptParamsDir = null;

        // ──────────────────────────────────────────────────────────────────
        // Plugin lifecycle
        // ──────────────────────────────────────────────────────────────────

        public override bool Init()
        {
            loopratehz = 1;
            return true;
        }

        public override bool Loaded()
        {
            _scriptParamsDir = ResolveOrCreateDir();
            if (_scriptParamsDir != null)
                LoadAllJsonFiles(_scriptParamsDir);
            return true;
        }

        public override bool Loop()
        {
            if (_customParams.Count > 0)
                EnsureInjected();
            return true;
        }

        public override bool Exit() { return true; }

        // ──────────────────────────────────────────────────────────────────
        // Directory resolution
        // ──────────────────────────────────────────────────────────────────

        private string ResolveOrCreateDir()
        {
            // 1. Next to the plugin file (preferred when running from plugins\ folder)
            if (!string.IsNullOrEmpty(FileName))
            {
                string dir = Path.Combine(Path.GetDirectoryName(FileName), FOLDER_NAME);
                if (Directory.Exists(dir))
                {
                    Log($"Using folder: {dir}");
                    return dir;
                }
            }

            // 2. MP ProgramData directory
            string dataDir = Path.Combine(Settings.GetDataDirectory(), FOLDER_NAME);
            if (Directory.Exists(dataDir))
            {
                Log($"Using folder: {dataDir}");
                return dataDir;
            }

            // Neither exists — create in ProgramData
            try
            {
                Directory.CreateDirectory(dataDir);
                Log($"Created folder: {dataDir}");
                Log($"Place your *.json files there and restart Mission Planner.");
                return dataDir;
            }
            catch (Exception ex)
            {
                Log($"Cannot create ScriptParams folder: {ex.Message}");
                return null;
            }
        }

        // ──────────────────────────────────────────────────────────────────
        // JSON loading
        // ──────────────────────────────────────────────────────────────────

        private void LoadAllJsonFiles(string dir)
        {
            string[] files = Directory.GetFiles(dir, "*.json");
            if (files.Length == 0)
            {
                Log($"No *.json files found in: {dir}");
                return;
            }

            int loaded = 0;
            foreach (string file in files)
            {
                XElement block = TryLoadJsonFile(file);
                if (block != null)
                {
                    _customParams.Add(block);
                    loaded++;
                }
            }

            Log($"Ready: {loaded}/{files.Length} file(s) loaded, {_customParams.Count} parameter block(s) total.");
        }

        private XElement TryLoadJsonFile(string path)
        {
            string filename = Path.GetFileName(path);
            try
            {
                string text = File.ReadAllText(path, Encoding.UTF8);

                JObject root;
                try
                {
                    root = JObject.Parse(text);
                }
                catch (JsonException ex)
                {
                    Log($"SKIP {filename}: JSON syntax error — {ex.Message}");
                    return null;
                }

                // Validate required top-level fields
                string groupName = (root["name"] as JValue)?.Value<string>();
                if (string.IsNullOrWhiteSpace(groupName))
                {
                    Log($"SKIP {filename}: missing required string field 'name'");
                    return null;
                }

                JArray paramsArray = root["params"] as JArray;
                if (paramsArray == null || paramsArray.Count == 0)
                {
                    Log($"SKIP {filename}: missing or empty 'params' array");
                    return null;
                }

                // Build <parameters name="..."> XML element
                XElement paramsEl = new XElement("parameters", new XAttribute("name", groupName));
                int validCount  = 0;
                int skippedCount = 0;

                foreach (JToken token in paramsArray)
                {
                    JObject p = token as JObject;
                    if (p == null) { skippedCount++; continue; }

                    string pName = (p["name"] as JValue)?.Value<string>();
                    if (string.IsNullOrWhiteSpace(pName))
                    {
                        Log($"  {filename}: skipping entry without 'name'");
                        skippedCount++;
                        continue;
                    }

                    XElement paramEl = new XElement("param", new XAttribute("name", pName));

                    string label = (p["label"] as JValue)?.Value<string>();
                    if (!string.IsNullOrEmpty(label))
                        paramEl.SetAttributeValue("humanName", label);

                    string doc = (p["doc"] as JValue)?.Value<string>();
                    if (!string.IsNullOrEmpty(doc))
                        paramEl.SetAttributeValue("documentation", doc);

                    string range = (p["range"] as JValue)?.Value<string>();
                    if (!string.IsNullOrEmpty(range))
                        paramEl.Add(new XElement("field", new XAttribute("name", "Range"), range));

                    string units = (p["units"] as JValue)?.Value<string>();
                    if (!string.IsNullOrEmpty(units))
                        paramEl.Add(new XElement("field", new XAttribute("name", "Units"), units));

                    string increment = (p["increment"] as JValue)?.Value<string>();
                    if (!string.IsNullOrEmpty(increment))
                        paramEl.Add(new XElement("field", new XAttribute("name", "Increment"), increment));

                    JObject values = p["values"] as JObject;
                    if (values != null && values.Count > 0)
                    {
                        XElement valuesEl = new XElement("values");
                        foreach (KeyValuePair<string, JToken> kv in values)
                        {
                            string label2 = (kv.Value as JValue)?.Value<string>() ?? kv.Value.ToString();
                            valuesEl.Add(new XElement("value", new XAttribute("code", kv.Key), label2));
                        }
                        paramEl.Add(valuesEl);
                    }

                    paramsEl.Add(paramEl);
                    validCount++;
                }

                string skipNote = skippedCount > 0 ? $", {skippedCount} skipped" : "";
                Log($"OK {filename}: '{groupName}', {validCount} params{skipNote}");
                return paramsEl;
            }
            catch (Exception ex)
            {
                Log($"SKIP {filename}: unexpected error — {ex.Message}");
                return null;
            }
        }

        // ──────────────────────────────────────────────────────────────────
        // Inject into MP's in-memory metadata via reflection
        // ──────────────────────────────────────────────────────────────────

        private void EnsureInjected()
        {
            try
            {
                FieldInfo field = typeof(ParameterMetaDataRepositoryAPMpdef)
                    .GetField("_parameterMetaDataXML",
                              BindingFlags.NonPublic | BindingFlags.Static);

                if (field == null)
                {
                    Log("Cannot find _parameterMetaDataXML (MP version mismatch?)");
                    return;
                }

                var dict = field.GetValue(null) as Dictionary<string, XDocument>;
                if (dict == null || dict.Count == 0)
                    return; // MP hasn't loaded any vehicle metadata yet

                foreach (KeyValuePair<string, XDocument> kv in dict.ToList())
                {
                    XElement root = kv.Value?.Root;
                    if (root == null) continue;

                    // Check if already injected into this specific XDocument instance
                    bool alreadyDone = root
                        .Descendants("parameters")
                        .Any(p => p.Attribute("injected")?.Value == MARKER);
                    if (alreadyDone) continue;

                    XElement container = root.Element("vehicles") ?? root;
                    foreach (XElement block in _customParams)
                    {
                        XElement clone = new XElement(block);
                        clone.SetAttributeValue("injected", MARKER);
                        container.Add(clone);
                    }

                    Log($"Injected into vehicle metadata: {kv.Key}");
                }
            }
            catch (Exception ex)
            {
                Log($"Inject error: {ex.Message}");
            }
        }

        // ──────────────────────────────────────────────────────────────────
        // Helpers
        // ──────────────────────────────────────────────────────────────────

        private static void Log(string msg)
        {
            _log.Info($"[ScriptParamLoader] {msg}");
            Console.WriteLine($"[ScriptParamLoader] {msg}");
        }
    }
}
